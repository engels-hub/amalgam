//! The analytic fast path of the fillet (S20 KH-04, design §4, design note
//! `kernel-robustness.md` §3.3).
//!
//! Constant-radius fillets whose rolling-ball blend is exactly a cylinder (a straight edge
//! between two planes) or a torus (a circular edge between planes, cylinders and cones on the
//! circle's axis: their meridian sections are straight, so the ball runs in a 2D corner of two
//! lines in every meridian plane) are built here without `ChFi3d`:
//!
//! 1. **Classify** each edge: spine (line or circle), the two faces' rays `a1`, `a2` in the
//!    cross-section, convexity, the ball centre `C`, the contact distance `d = r / tan γ`.
//! 2. **Scope**: the contact strips (the face area between the edge and its contact line) lie
//!    inside their faces and do not overlap another strip on the same face; every end vertex is
//!    one the boolean resolves exactly (below). Anything else is out of scope and runs the KH-03
//!    chain unchanged. [`super::fillet::fillet`] runs the fast path only after the direct
//!    `MakeFillet` attempt failed or was refused (owner, QUESTIONS #105).
//! 3. **Tools**: the cross-section between the arc and the edge (closed beyond the edge, away
//!    from the ball) swept along the spine (`prism` / `revol`): convex edges are cut away,
//!    concave ones fused on, with the General Fuse booleans and the fuzzy ladder up to 1e-5 mm.
//! 4. **Checks** on top of the chain's gate: no input face the tools must not touch changed;
//!    no two input faces merged; when every tool ends exactly, the gate's volume bounds shrink
//!    to the analytic volume ± 1e-7 relative (cross-section area × length, or Pappus).
//!
//! End vertices (not closed circles):
//! - **exact end**: the vertex has three faces and the third (end) face is a plane normal to
//!   the spine; the tool stops in that plane (also for a tangent continuation into another
//!   in-scope edge with the same section: the two tools meet face to face);
//! - **extended end** (straight spines): the vertex has three planar faces and three edges of
//!   the same convexity as the filleted one, so the solid is locally the intersection (convex)
//!   or the union (concave) of three half-spaces; the tool runs past the end face, and where two
//!   filleted edges meet there (a loop corner) the two tools overlap into the miter.
//!
//! - **corner** (KH-19, straight spines): exactly three filleted edges meet at a vertex of three
//!   planes. Each tool stops at a *setback* plane normal to its spine, far enough from the
//!   vertex that no two contact strips overlap there; [`super::corner`] then cuts the corner
//!   region out of the boolean result and fills the hole with a G1 patch.
//! - **mixed two-blend vertex** (KH-19, straight spines): two filleted edges of one convexity
//!   meet at a vertex of three planes whose third edge is the other way (a reflex corner of the
//!   face they share); each tool stops in its section plane through the vertex, where its edge
//!   ends.
//!
//! More than three filleted edges at a vertex are out of scope.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};

use amg_core::{Dir3, Line3, Plane, Point3, Tolerance, Vec2, Vec3};
use amg_jobs::JobCtx;

use crate::error::{KResult, KernelError};
use crate::geom::{Curve2d, Curve3, Loop2, PlanarProfile, ProfileEdge2, Surface, Tag};
use crate::history::{InputSub, OpResult, OpRole, Relation, ShapeHistory};
use crate::kernel::BrepKernel;
use crate::opts::{
    BoolOp, BoolOpts, FilletOpts, FilletShape, FilletSpec, PrismExtent, PrismOpts, UnifyOpts,
};
use crate::shape::{EdgeId, FaceId, Shape, SubKind, SubShape, VertexId};

use super::corner::{self, CornerBlend, CornerFace, CornerLimits, CornerSpec, PatchKind, Setbacks};

/// The largest fuzzy value the fast path uses, mm (KH-04 Done-when 2: results within 1e-5 mm).
pub(crate) const FAST_FUZZY_CAP: f64 = 1e-5;
/// Relative tolerance of the exact-volume check.
const VOLUME_REL_TOL: f64 = 1e-7;
/// Thinnest blend the fast path builds (gap between the arc and the edge), mm.
const MIN_THICKNESS: f64 = 1e-5;
/// Smallest and largest interior angle in scope, rad.
const MIN_ANGLE: f64 = PI / 180.0;
/// Interior angles within this of π are tangent edges: nothing to blend.
const TANGENT_ANGLE: f64 = 1e-6;
/// Two directions are parallel within this (1 − cos).
const PARALLEL: f64 = 1e-10;
/// Sine of the angle within which an edge counts as continuing another tangentially for
/// `MakeFillet`'s propagation (KH-03 `PROPAGATION_ANGLE`); between that and [`PARALLEL`] the
/// junction is ambiguous and out of scope.
const PROPAGATION_COS: f64 = 0.999_800_006_666; // cos(2e-2)
/// End faces at least this steep (|n·t|) for an extended end.
const MIN_END_COS: f64 = 0.2;
/// Most boundary samples per edge.
const MAX_SAMPLES: usize = 4096;
/// A setback tool keeps at least this fraction of its radius in length.
const MIN_TOOL_FRACTION: f64 = 0.1;
/// Setbacks are this much longer than the least that keeps the contact strips apart (KH-19).
const SETBACK_MARGIN: f64 = 0.25;
/// Smallest setback, as a fraction of the radius (KH-19).
const MIN_SETBACK: f64 = 0.5;
/// A corner face whose angle at the vertex is within this of π is out of scope, rad.
const FLAT_FACE_ANGLE: f64 = 1e-3;
/// A face path's middle control point lies at least this fraction of the setback short of
/// each contact point, along the contact line (KH-19).
const MIN_PATH_LEAD: f64 = 0.15;
/// Points per face path in the corner checks.
const PATH_SAMPLES: usize = 24;

fn cross2(a: Vec2, b: Vec2) -> f64 {
    a.x * b.y - a.y * b.x
}

/// The counter-clockwise angle from `a` to `b`, in `[0, 2π)`.
fn ccw_angle(a: Vec2, b: Vec2) -> f64 {
    let t = cross2(a, b).atan2(a.dot(b));
    if t < 0.0 { t + TAU } else { t }
}

fn rotate(a: Vec2, t: f64) -> Vec2 {
    let (s, c) = t.sin_cos();
    Vec2::new(c * a.x - s * a.y, s * a.x + c * a.y)
}

/// The edge as a spine: a line or a circle, with the cross-section basis `(eu, ev)` at each
/// spine parameter `σ` (mm along a line, rad around a circle).
#[derive(Clone, Debug)]
enum Spine {
    Line {
        e0: Point3,
        t: Vec3,
        len: f64,
        eu: Vec3,
        ev: Vec3,
    },
    Circle {
        c: Point3,
        n: Vec3,
        x: Vec3,
        y: Vec3,
        r: f64,
        phi0: f64,
        phi1: f64,
        closed: bool,
    },
}

impl Spine {
    fn of(s: &Shape, e: EdgeId) -> Option<Spine> {
        match s.curve(e)? {
            (Curve3::Line { origin, dir }, t0, t1) => {
                let t = dir.get();
                let lo = t0.min(t1);
                let len = (t1 - t0).abs();
                if !(len.is_finite() && len > 1e-6) {
                    return None;
                }
                let eu = dir.any_orthogonal().get();
                let ev = t.cross(eu);
                Some(Spine::Line {
                    e0: origin + t * lo,
                    t,
                    len,
                    eu,
                    ev,
                })
            }
            (Curve3::Circle { frame, radius }, t0, t1) => {
                let (phi0, phi1) = (t0.min(t1), t0.max(t1));
                let span = phi1 - phi0;
                if !(radius.is_finite() && radius > 1e-6 && span > 1e-9 && span <= TAU + 1e-9) {
                    return None;
                }
                Some(Spine::Circle {
                    c: frame.origin,
                    n: frame.normal.get(),
                    x: frame.x.get(),
                    y: frame.y.get(),
                    r: radius,
                    phi0,
                    phi1,
                    closed: (span - TAU).abs() <= 1e-9,
                })
            }
            _ => None,
        }
    }

    fn range(&self) -> (f64, f64) {
        match *self {
            Spine::Line { len, .. } => (0.0, len),
            Spine::Circle { phi0, phi1, .. } => (phi0, phi1),
        }
    }

    fn closed(&self) -> bool {
        matches!(self, Spine::Circle { closed: true, .. })
    }

    /// Spine units per mm at the edge (1 for a line, 1/R for a circle).
    fn per_mm(&self) -> f64 {
        match *self {
            Spine::Line { .. } => 1.0,
            Spine::Circle { r, .. } => 1.0 / r,
        }
    }

    /// The spine point, the cross-section basis and the unit tangent at `sigma`.
    fn frame(&self, sigma: f64) -> (Point3, Vec3, Vec3, Vec3) {
        match *self {
            Spine::Line { e0, t, eu, ev, .. } => (e0 + t * sigma, eu, ev, t),
            Spine::Circle { c, n, x, y, r, .. } => {
                let (sn, cs) = sigma.sin_cos();
                let rho = x * cs + y * sn;
                (c + rho * r, rho, n, n.cross(rho))
            }
        }
    }

    /// The 3D point at `sigma` and cross-section coordinates `q`.
    fn at(&self, sigma: f64, q: Vec2) -> Point3 {
        let (p, eu, ev, _) = self.frame(sigma);
        p + eu * q.x + ev * q.y
    }

    /// `(σ, q)` of a point.
    fn coords(&self, p: Point3) -> (f64, Vec2) {
        match *self {
            Spine::Line { e0, t, eu, ev, .. } => {
                let w = p - e0;
                (w.dot(t), Vec2::new(w.dot(eu), w.dot(ev)))
            }
            Spine::Circle {
                c,
                n,
                x,
                y,
                r,
                phi0,
                ..
            } => {
                let w = p - c;
                let z = w.dot(n);
                let radial = w - n * z;
                let mut phi = radial.dot(y).atan2(radial.dot(x));
                while phi < phi0 {
                    phi += TAU;
                }
                while phi >= phi0 + TAU {
                    phi -= TAU;
                }
                (phi, Vec2::new(radial.length() - r, z))
            }
        }
    }

    /// Whether `sigma` is strictly inside the spine's range by `eps` mm.
    fn inside(&self, sigma: f64, eps: f64) -> bool {
        if self.closed() {
            return true;
        }
        let (lo, hi) = self.range();
        let e = eps * self.per_mm();
        sigma > lo + e && sigma < hi - e
    }

    /// `n` + 1 parameters over the range (`n` intervals).
    fn samples(&self, n: usize) -> impl Iterator<Item = f64> + '_ {
        let (lo, hi) = self.range();
        #[allow(clippy::cast_precision_loss, reason = "n ≤ MAX_SAMPLES")]
        (0..=n).map(move |i| lo + (hi - lo) * (i as f64) / (n as f64))
    }

    /// The spine's length, mm.
    fn length(&self) -> f64 {
        let (lo, hi) = self.range();
        (hi - lo) / self.per_mm()
    }
}

/// The cross-section of an edge between two faces whose sections are straight.
#[derive(Clone, Debug)]
struct Corner {
    spine: Spine,
    faces: [FaceId; 2],
    /// The faces' rays from the edge, unit, in the cross-section.
    a: [Vec2; 2],
    /// The material's interior angle, rad.
    alpha: f64,
    /// The unit bisector of the material sector.
    bisector: Vec2,
}

impl Corner {
    fn convex(&self) -> bool {
        self.alpha < PI
    }
}

/// The outward normal of face `f` at its point `p`.
fn face_normal(k: &dyn BrepKernel, s: &Shape, f: FaceId, p: Point3) -> Option<Vec3> {
    if let Surface::Plane(plane) = s.surface(f) {
        let n = plane.normal.get();
        return Some(if s.face_reversed(f) { -n } else { n });
    }
    let (uv, _) = k.project_point_on_face(s, f, p).ok()?;
    Some(k.eval_surface(s, f, uv).ok()?.normal.get())
}

/// Whether face `f` of the edge has a meridian (cross-section) that is a straight line.
fn straight_section(s: &Shape, f: FaceId, spine: &Spine) -> bool {
    match (spine, s.surface(f)) {
        (Spine::Line { .. }, Surface::Plane(_)) => true,
        (Spine::Circle { c, n, .. }, surface) => {
            let on_axis = |frame: &Plane| {
                let axis = frame.normal.get();
                let w = *c - frame.origin;
                1.0 - axis.dot(*n).abs() <= PARALLEL && (w - axis * w.dot(axis)).length() <= 1e-7
            };
            match surface {
                Surface::Plane(plane) => 1.0 - plane.normal.get().dot(*n).abs() <= PARALLEL,
                Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => on_axis(&frame),
                _ => false,
            }
        }
        _ => false,
    }
}

/// The cross-section of edge `e`, when its faces have straight sections.
fn corner(k: &dyn BrepKernel, s: &Shape, e: EdgeId) -> Option<Corner> {
    let &[f1, f2] = s.edge_faces(e) else {
        return None;
    };
    if f1 == f2 {
        return None;
    }
    let spine = Spine::of(s, e)?;
    if !(straight_section(s, f1, &spine) && straight_section(s, f2, &spine)) {
        return None;
    }
    let (lo, hi) = spine.range();
    let mid = 0.5 * (lo + hi);
    let (p, eu, ev, t) = spine.frame(mid);
    let probe = 1e-4 * (1.0 + spine.length().min(1.0));
    let mut a = [Vec2::ZERO; 2];
    let mut n2 = [Vec2::ZERO; 2];
    for (i, f) in [f1, f2].into_iter().enumerate() {
        let n = face_normal(k, s, f, p)?;
        if n.dot(t).abs() > 1e-6 {
            return None;
        }
        let nn = Vec2::new(n.dot(eu), n.dot(ev));
        let len = nn.length();
        if len < 0.5 {
            return None;
        }
        n2[i] = nn / len;
        let cand = Vec2::new(-n2[i].y, n2[i].x);
        let on_face = |dir: Vec2| {
            let q = p + (eu * dir.x + ev * dir.y) * probe;
            k.project_point_on_face(s, f, q)
                .is_ok_and(|(_, proj)| (proj - q).length() < 0.25 * probe)
        };
        a[i] = match (on_face(cand), on_face(-cand)) {
            (true, false) => cand,
            (false, true) => -cand,
            _ => return None,
        };
    }
    // The material sector starts at a1 and turns towards −n1.
    let ccw = cross2(a[0], -n2[0]) > 0.0;
    // Consistency: from a2 the sector turns towards −n2, the other way round.
    if (cross2(a[1], -n2[1]) > 0.0) == ccw {
        return None;
    }
    let alpha = if ccw {
        ccw_angle(a[0], a[1])
    } else {
        ccw_angle(a[1], a[0])
    };
    if !(MIN_ANGLE..=TAU - MIN_ANGLE).contains(&alpha) || (alpha - PI).abs() < TANGENT_ANGLE {
        return None;
    }
    let bisector = rotate(a[0], if ccw { 0.5 * alpha } else { -0.5 * alpha });
    Some(Corner {
        spine,
        faces: [f1, f2],
        a,
        alpha,
        bisector,
    })
}

/// How a blend's tool ends at one end of its spine.
#[derive(Clone, Copy, Debug, PartialEq)]
enum End {
    /// Closed spine: no end.
    None,
    /// The tool stops in the cross-section plane.
    Exact,
    /// The tool runs on by `by` mm, past an end face that is perpendicular to the spine or not.
    Extended { by: f64, perpendicular: bool },
    /// The tool stops `by` mm before the vertex, in the spine's normal plane there (KH-19: a
    /// corner patch fills the rest).
    Setback { by: f64 },
}

/// One edge of the fast path.
#[derive(Clone, Debug)]
struct Blend {
    edge: EdgeId,
    r: f64,
    corner: Corner,
    /// Unit direction from the edge to the ball centre in the cross-section.
    bc: Vec2,
    /// Half the angle of the sector the ball rolls in.
    gamma: f64,
    /// Contact distance from the edge, mm.
    d: f64,
    /// Distance of the tool's outer corner from the edge, mm.
    h: f64,
    /// The vertices at the spine's start and end (equal on a closed spine).
    verts: [VertexId; 2],
    ends: [End; 2],
    /// The tangent chain (contour) index.
    contour: u32,
}

impl Blend {
    fn new(edge: EdgeId, r: f64, corner: Corner, s: &Shape) -> Option<Blend> {
        let convex = corner.convex();
        let (gamma, bc) = if convex {
            (0.5 * corner.alpha, corner.bisector)
        } else {
            (0.5 * (TAU - corner.alpha), -corner.bisector)
        };
        let d = r / gamma.tan();
        let thickness = r / gamma.sin() - r;
        if !(d.is_finite() && thickness >= MIN_THICKNESS) {
            return None;
        }
        let h = (0.5 * d).max(0.05 * r).max(1e-3);
        if let Spine::Circle { r: big_r, .. } = corner.spine {
            // The revolved section (its corners and the arc between the contacts) must stay
            // off the axis.
            let c = bc * (r / gamma.sin());
            let (t1, t2) = (corner.a[0] * d, corner.a[1] * d);
            let start = (t1 - c).y.atan2((t1 - c).x);
            let mut sweep = (t2 - c).y.atan2((t2 - c).x) - start;
            while sweep > PI {
                sweep -= TAU;
            }
            while sweep <= -PI {
                sweep += TAU;
            }
            #[allow(clippy::cast_precision_loss, reason = "i ≤ 64")]
            let arc = (0..=64).map(|i| c.x + r * (start + sweep * f64::from(i) / 64.0).cos());
            let lowest = [t1.x, t2.x, (-bc * h).x]
                .into_iter()
                .chain(arc)
                .fold(f64::INFINITY, f64::min);
            if big_r + lowest <= 1e-6 * (1.0 + big_r) {
                return None;
            }
        }
        let [v0, v1] = s.edge_vertices(edge);
        let (lo, _) = corner.spine.range();
        let start = corner.spine.at(lo, Vec2::ZERO);
        let verts = if corner.spine.closed() {
            [v0, v0]
        } else if (s.vertex_point(v0) - start).length() <= (s.vertex_point(v1) - start).length() {
            [v0, v1]
        } else {
            [v1, v0]
        };
        let ends = if corner.spine.closed() {
            [End::None; 2]
        } else {
            [End::Exact; 2]
        };
        Some(Blend {
            edge,
            r,
            corner,
            bc,
            gamma,
            d,
            h,
            verts,
            ends,
            contour: 0,
        })
    }

    fn convex(&self) -> bool {
        self.corner.convex()
    }

    fn center(&self) -> Vec2 {
        self.bc * (self.r / self.gamma.sin())
    }

    /// The contact point on face side `i`.
    fn contact(&self, i: usize) -> Vec2 {
        self.corner.a[i] * self.d
    }

    /// The tool's outer corner, on the far side of the edge from the ball.
    fn outer(&self) -> Vec2 {
        -self.bc * self.h
    }

    /// The tool's largest distance from the spine, mm.
    fn reach(&self) -> f64 {
        self.d.max(self.h)
    }

    /// Whether `p` lies strictly inside the contact strip on face side `i`.
    fn in_strip(&self, i: usize, p: Point3, eps: f64) -> bool {
        let (sigma, q) = self.corner.spine.coords(p);
        if !self.corner.spine.inside(sigma, eps) {
            return false;
        }
        let a = self.corner.a[i];
        let t = q.dot(a);
        t > eps && t < self.d - eps && cross2(q, a).abs() <= 1e-6 * (1.0 + self.d)
    }

    /// Whether `p` lies on the far boundary (the contact line) of the strip on side `i`.
    fn on_contact(&self, i: usize, p: Point3, eps: f64) -> bool {
        let (_, q) = self.corner.spine.coords(p);
        let a = self.corner.a[i];
        (q.dot(a) - self.d).abs() <= eps && cross2(q, a).abs() <= 1e-6 * (1.0 + self.d)
    }

    /// The material cross-section between the arc and the edge: area (mm²) and centroid.
    fn section(&self) -> (f64, Vec2) {
        let (r, d) = (self.r, self.d);
        let theta = PI - 2.0 * self.gamma;
        let c = self.center();
        let (t1, t2) = (self.contact(0), self.contact(1));
        let tri = 0.5 * d * r;
        let kite = 2.0 * tri;
        let kite_c = ((t1 + c) / 3.0 + (c + t2) / 3.0) * 0.5;
        let sector = 0.5 * r * r * theta;
        let half = 0.5 * theta;
        let sector_c = if half > 1e-12 {
            c - self.bc * (2.0 * r * half.sin() / (3.0 * half))
        } else {
            c - self.bc * (2.0 * r / 3.0)
        };
        // r²(cot γ − (π/2 − γ)) without cancellation trouble at the scales in scope.
        let area = r * r * (1.0 / self.gamma.tan() - (0.5 * PI - self.gamma));
        if area <= 0.0 {
            return (0.0, Vec2::ZERO);
        }
        let centroid = (kite_c * kite - sector_c * sector) / area;
        (area, centroid)
    }

    /// The analytic volume of the tool's material part, mm³ (exact ends only).
    fn volume(&self) -> f64 {
        let (area, centroid) = self.section();
        match self.corner.spine {
            Spine::Line { len, .. } => area * len,
            Spine::Circle { r, phi0, phi1, .. } => area * (r + centroid.x) * (phi1 - phi0),
        }
    }
}

/// The fast path's plan: every edge (requested and tangent-propagated) as a blend.
#[derive(Clone, Debug)]
pub(crate) struct Plan {
    blends: Vec<Blend>,
    /// Input faces the tools may change.
    allowed: BTreeSet<FaceId>,
    /// Every tool ends exactly and no two tools overlap: the volume is known.
    exact_volume: Option<f64>,
    /// The three-edge corners (KH-19), patched after the booleans.
    pub(crate) corners: Vec<CornerSpec>,
    /// Run the corner patches' G1 check (S04 SOL-21: off with BRepCheck, in previews).
    pub(crate) check_patches: bool,
}

impl Plan {
    /// Bounds the result volume must lie in when it is known exactly (module docs, check 4).
    pub(crate) fn volume_bounds(&self) -> Option<(f64, f64)> {
        self.exact_volume.map(|v| {
            let slack = VOLUME_REL_TOL * v.abs() + 1e-9;
            (v - slack, v + slack)
        })
    }
}

/// The fast-path plan for `edges` of `s` (already extended by tangent propagation), or `None`
/// when any edge or vertex is out of scope. Three-edge corners get KH-19's automatic setbacks.
pub(crate) fn plan(
    k: &dyn BrepKernel,
    s: &Shape,
    edges: &[(EdgeId, FilletSpec)],
    base: &FilletOpts,
    volume: Option<f64>,
) -> Option<Plan> {
    plan_with(k, s, edges, base, volume, &Setbacks::default())
}

/// [`plan`] with the setbacks of three-edge corners from `setbacks` (S04 SOL-21): a corner
/// whose setback is given is out of scope when it is below the automatic one (KH-19's rule, the
/// smallest that keeps the contact strips and the face paths apart) or leaves a blend's tool
/// too short.
pub(crate) fn plan_with(
    k: &dyn BrepKernel,
    s: &Shape,
    edges: &[(EdgeId, FilletSpec)],
    base: &FilletOpts,
    volume: Option<f64>,
    setbacks: &Setbacks,
) -> Option<Plan> {
    if edges.is_empty() || base.shape != FilletShape::Rational || s.solids().len() != 1 {
        return None;
    }
    let n_edges = s.count(SubKind::Edge);
    let mut blends: Vec<Blend> = Vec::with_capacity(edges.len());
    for (e, spec) in edges {
        let FilletSpec::Constant(r) = spec else {
            return None;
        };
        if e.0 >= n_edges || !(r.is_finite() && *r > 0.0) || blends.iter().any(|b| b.edge == *e) {
            return None;
        }
        let Some(c) = corner(k, s, *e) else {
            tracing::debug!(
                "analytic fillet: edge {} has no straight cross-section",
                e.0
            );
            return None;
        };
        let Some(b) = Blend::new(*e, *r, c, s) else {
            tracing::debug!(
                "analytic fillet: edge {}: blend too thin or off the axis",
                e.0
            );
            return None;
        };
        blends.push(b);
    }
    let Some(corners) = ends(k, s, &mut blends, setbacks) else {
        tracing::debug!("analytic fillet: an end vertex is out of scope");
        return None;
    };
    contours(&mut blends);
    let Some(allowed) = strips(k, s, &blends) else {
        tracing::debug!("analytic fillet: a contact strip leaves its face or overlaps another");
        return None;
    };
    if !corners.iter().all(|c| corner_clear(k, s, c)) {
        tracing::debug!("analytic fillet: a corner region reaches another edge of its face");
        return None;
    }
    let exact = corners.is_empty()
        && blends.iter().all(|b| {
            b.ends.iter().all(|e| {
                matches!(
                    e,
                    End::Exact
                        | End::None
                        | End::Extended {
                            perpendicular: true,
                            ..
                        }
                )
            })
        });
    let exact_volume = if exact {
        let v = match volume {
            Some(v) => v,
            None => s.volume().ok()?,
        };
        Some(blends.iter().fold(v, |acc, b| {
            if b.convex() {
                acc - b.volume()
            } else {
                acc + b.volume()
            }
        }))
    } else {
        None
    };
    Some(Plan {
        blends,
        allowed,
        exact_volume,
        corners,
        check_patches: true,
    })
}

/// S04 SOL-21: the three-edge corners of the plan for `edges` (tangent-propagated) with KH-19's
/// automatic setbacks, and the range a given setback may take at each, or `None` when the edge
/// set is out of the fast path's scope.
pub(crate) fn corner_limits(
    k: &dyn BrepKernel,
    s: &Shape,
    edges: &[(EdgeId, FilletSpec)],
) -> Option<Vec<CornerLimits>> {
    let plan = plan(k, s, edges, &FilletOpts::default(), None)?;
    let mut out = Vec::with_capacity(plan.corners.len());
    for c in &plan.corners {
        let mut legs: Vec<(EdgeId, f64)> = Vec::with_capacity(3);
        let mut max = f64::INFINITY;
        for b in &plan.blends {
            let Some(side) = (0..2).find(|&i| b.verts[i] == c.vertex && !b.corner.spine.closed())
            else {
                continue;
            };
            let End::Setback { by } = b.ends[side] else {
                continue;
            };
            let other = match b.ends[1 - side] {
                End::Setback { by } if b.verts[1 - side] != c.vertex => by,
                _ => 0.0,
            };
            max = max.min(b.corner.spine.length() - other - MIN_TOOL_FRACTION * b.r);
            legs.push((b.edge, by));
        }
        let [a, b, d] = legs.as_slice() else {
            return None;
        };
        out.push(CornerLimits {
            vertex: c.vertex,
            point: c.point,
            edges: [a.0, b.0, d.0],
            auto: [a.1, b.1, d.1],
            max: max * (1.0 - 1e-9),
        });
    }
    Some(out)
}

/// The leaving direction of edge `e` at vertex `v` (unit), from the spine.
fn leaving(b: &Spine, at_start: bool) -> Vec3 {
    let (lo, hi) = b.range();
    let (_, _, _, t) = b.frame(if at_start { lo } else { hi });
    if at_start { t } else { -t }
}

/// The faces and edges around vertex `v` (seam edges left out).
fn around(s: &Shape, v: VertexId) -> (BTreeSet<FaceId>, BTreeSet<EdgeId>) {
    let mut faces = BTreeSet::new();
    let mut edges = BTreeSet::new();
    for &e in s.vertex_edges(v) {
        let fs = s.edge_faces(e);
        if fs.len() == 2 && fs[0] == fs[1] {
            continue;
        }
        edges.insert(e);
        faces.extend(fs.iter().copied());
    }
    (faces, edges)
}

/// Decides how every blend ends (module docs) and returns the three-edge corners, or `None`
/// when an end is out of scope.
fn ends(
    k: &dyn BrepKernel,
    s: &Shape,
    blends: &mut [Blend],
    setbacks: &Setbacks,
) -> Option<Vec<CornerSpec>> {
    let mut at: BTreeMap<u32, Vec<(usize, usize)>> = BTreeMap::new();
    for (i, b) in blends.iter().enumerate() {
        if b.corner.spine.closed() {
            at.entry(b.verts[0].0).or_default().push((i, 2));
        } else {
            for side in 0..2 {
                at.entry(b.verts[side].0).or_default().push((i, side));
            }
        }
    }
    let mut decided: Vec<[End; 2]> = blends.iter().map(|b| b.ends).collect();
    let mut corners = Vec::new();
    for (&v, users) in &at {
        let v = VertexId(v);
        if users.iter().any(|&(_, side)| side == 2) {
            // A closed spine's vertex: nothing else may be blended there.
            if users.len() > 1 {
                return None;
            }
            continue;
        }
        let (faces, vedges) = around(s, v);
        match users.as_slice() {
            [(i, side)] => {
                let b = &blends[*i];
                let dir = leaving(&b.corner.spine, *side == 0);
                // An edge that continues this one almost tangentially is propagated by
                // `MakeFillet`; the caller's set must already hold it.
                for &o in &vedges {
                    if o == b.edge {
                        continue;
                    }
                    let od = other_leaving(k, s, o, v)?;
                    if dir.dot(od) < -PROPAGATION_COS {
                        tracing::debug!(
                            "analytic fillet: vertex {}: unpropagated tangent edge",
                            v.0
                        );
                        return None;
                    }
                }
                let Some(end) = single_end(k, s, b, *side, v, &faces, &vedges) else {
                    tracing::debug!(
                        "analytic fillet: vertex {}: {} faces, {} edges, no exact or extended end",
                        v.0,
                        faces.len(),
                        vedges.len()
                    );
                    return None;
                };
                decided[*i][*side] = end;
            }
            [(i, si), (j, sj)] => {
                let (bi, bj) = (&blends[*i], &blends[*j]);
                if bi.edge == bj.edge {
                    return None;
                }
                let di = leaving(&bi.corner.spine, *si == 0);
                let dj = leaving(&bj.corner.spine, *sj == 0);
                let cos = di.dot(dj);
                if cos <= -(1.0 - PARALLEL) {
                    // A tangent junction: both tools stop in the same section plane, which
                    // must hold the same profile.
                    if (bi.r - bj.r).abs() > 1e-12 * bi.r.max(1.0)
                        || bi.convex() != bj.convex()
                        || !same_profile(bi, *si, bj, *sj)
                    {
                        tracing::debug!("analytic fillet: vertex {}: sections differ", v.0);
                        return None;
                    }
                    decided[*i][*si] = End::Exact;
                    decided[*j][*sj] = End::Exact;
                } else if cos < -PROPAGATION_COS {
                    tracing::debug!("analytic fillet: vertex {}: nearly tangent ({cos})", v.0);
                    return None;
                } else if bi.convex() == bj.convex()
                    && third_edge_opposes(k, s, bi, bj, v, &faces, &vedges)
                {
                    // KH-19: a corner of two blends whose third edge is the other way (a reflex
                    // corner of the face they share): each blend ends where its edge ends, in
                    // its section plane through the vertex; the tools do not meet.
                    decided[*i][*si] = End::Exact;
                    decided[*j][*sj] = End::Exact;
                } else {
                    // A loop corner: both extended into the miter.
                    let (Some(mi), Some(mj)) = (
                        extended(k, s, bi, *si, v, &faces, &vedges),
                        extended(k, s, bj, *sj, v, &faces, &vedges),
                    ) else {
                        tracing::debug!("analytic fillet: vertex {}: corner not extendable", v.0);
                        return None;
                    };
                    if bi.convex() != bj.convex() {
                        return None;
                    }
                    decided[*i][*si] = End::Extended {
                        by: mi,
                        perpendicular: false,
                    };
                    decided[*j][*sj] = End::Extended {
                        by: mj,
                        perpendicular: false,
                    };
                }
            }
            [a, b, c] => {
                let want = setbacks.of(v);
                let Some((by_leg, spec)) = corner_vertex(k, s, blends, [*a, *b, *c], v, want)
                else {
                    tracing::debug!("analytic fillet: vertex {}: corner out of scope", v.0);
                    return None;
                };
                for ((i, side), by) in [*a, *b, *c].into_iter().zip(by_leg) {
                    decided[i][side] = End::Setback { by };
                }
                corners.push(spec);
            }
            _ => {
                tracing::debug!(
                    "analytic fillet: vertex {}: {} blends meet",
                    v.0,
                    users.len()
                );
                return None;
            }
        }
    }
    // Setback tools must keep some length.
    for (b, e) in blends.iter().zip(&decided) {
        let back: f64 = e
            .iter()
            .map(|x| match x {
                End::Setback { by } => *by,
                _ => 0.0,
            })
            .sum();
        if back > 0.0 && back + MIN_TOOL_FRACTION * b.r >= b.corner.spine.length() {
            tracing::debug!("analytic fillet: edge {}: setbacks overlap", b.edge.0);
            return None;
        }
    }
    for (b, e) in blends.iter_mut().zip(decided) {
        b.ends = e;
    }
    Some(corners)
}

/// KH-19: whether `v` is a vertex of three planes and three straight edges, two of them `a`'s
/// and `b`'s and the third of the other convexity.
fn third_edge_opposes(
    k: &dyn BrepKernel,
    s: &Shape,
    a: &Blend,
    b: &Blend,
    _v: VertexId,
    faces: &BTreeSet<FaceId>,
    vedges: &BTreeSet<EdgeId>,
) -> bool {
    if faces.len() != 3
        || vedges.len() != 3
        || !faces
            .iter()
            .all(|f| matches!(s.surface(*f), Surface::Plane(_)))
        || !matches!(a.corner.spine, Spine::Line { .. })
        || !matches!(b.corner.spine, Spine::Line { .. })
    {
        return false;
    }
    let Some(&o) = vedges.iter().find(|&&e| e != a.edge && e != b.edge) else {
        return false;
    };
    corner(k, s, o).is_some_and(|c| c.convex() != a.convex())
}

/// The leaving direction of edge `o` at vertex `v`.
fn other_leaving(k: &dyn BrepKernel, s: &Shape, o: EdgeId, v: VertexId) -> Option<Vec3> {
    let ends = k.edge_ends(s, o).ok()?;
    let [v0, v1] = s.edge_vertices(o);
    if v0 == v {
        Some(ends.t0.get())
    } else if v1 == v {
        Some(-ends.t1.get())
    } else {
        None
    }
}

/// Whether two blends have the same section at their shared vertex: the same ball centre and
/// the same two contact points (in either order).
fn same_profile(a: &Blend, sa: usize, b: &Blend, sb: usize) -> bool {
    let at = |x: &Blend, side: usize| {
        let (lo, hi) = x.corner.spine.range();
        let sigma = if side == 0 { lo } else { hi };
        (
            [
                x.corner.spine.at(sigma, x.contact(0)),
                x.corner.spine.at(sigma, x.contact(1)),
            ],
            x.corner.spine.at(sigma, x.center()),
        )
    };
    let (pa, ca) = at(a, sa);
    let (pb, cb) = at(b, sb);
    let tol = 1e-7 * (1.0 + a.r);
    let near = |p: Point3, q: Point3| (p - q).length() <= tol;
    near(ca, cb)
        && ((near(pa[0], pb[0]) && near(pa[1], pb[1]))
            || (near(pa[0], pb[1]) && near(pa[1], pb[0])))
}

/// The end of blend `b` at its only filleted vertex `v` (`side` 0 = spine start).
fn single_end(
    k: &dyn BrepKernel,
    s: &Shape,
    b: &Blend,
    side: usize,
    v: VertexId,
    faces: &BTreeSet<FaceId>,
    vedges: &BTreeSet<EdgeId>,
) -> Option<End> {
    if faces.len() != 3 {
        return None;
    }
    let end_face = *faces.iter().find(|f| !b.corner.faces.contains(f))?;
    let dir = leaving(&b.corner.spine, side == 0);
    let perpendicular = matches!(s.surface(end_face), Surface::Plane(plane)
        if 1.0 - plane.normal.get().dot(dir).abs() <= PARALLEL);
    // A tool running on past the end face avoids coplanar caps (slow in the booleans); past a
    // perpendicular end face it removes or adds nothing more, so the volume stays known.
    if let Some(m) = extended(k, s, b, side, v, faces, vedges) {
        return Some(End::Extended {
            by: m,
            perpendicular,
        });
    }
    perpendicular.then_some(End::Exact)
}

/// The extension of straight blend `b` past vertex `v`, when `v` is a locally convex (concave)
/// vertex of three planes and three edges as convex (concave) as `b`.
fn extended(
    k: &dyn BrepKernel,
    s: &Shape,
    b: &Blend,
    side: usize,
    _v: VertexId,
    faces: &BTreeSet<FaceId>,
    vedges: &BTreeSet<EdgeId>,
) -> Option<f64> {
    if !matches!(b.corner.spine, Spine::Line { .. }) || faces.len() != 3 || vedges.len() != 3 {
        return None;
    }
    if !faces
        .iter()
        .all(|f| matches!(s.surface(*f), Surface::Plane(_)))
    {
        return None;
    }
    for &o in vedges {
        if o == b.edge {
            continue;
        }
        if corner(k, s, o)?.convex() != b.convex() {
            return None;
        }
    }
    let end_face = *faces.iter().find(|f| !b.corner.faces.contains(f))?;
    let Surface::Plane(plane) = s.surface(end_face) else {
        return None;
    };
    let dir = leaving(&b.corner.spine, side == 0);
    let c = plane.normal.get().dot(dir).abs();
    if c < MIN_END_COS {
        return None;
    }
    let tan = (1.0 - c * c).max(0.0).sqrt() / c;
    let reach = b.reach();
    Some(reach * (1.1 + tan))
}

/// A corner face, its two legs `(leg, face side)` and its sector angle at the vertex.
type OnFace = (FaceId, (usize, usize), (usize, usize), f64);

/// KH-19: the setbacks of the three straight blends `users` meeting at vertex `v` of three
/// planes, and the corner they leave for the patch, or `None` when the corner is out of scope.
///
/// On each face the two blends' contact strips overlap near the vertex in a parallelogram (a
/// face angle below π) or not at all (above π). A blend's setback is the farthest that
/// parallelogram, and the point `K` where the two contact lines cross, reach along its edge on
/// either face, plus [`SETBACK_MARGIN`], and at least [`MIN_SETBACK`] times the radius. The
/// patch boundary on a face is the quadratic Bézier from one blend's contact point at its
/// setback through `K` to the other's: it leaves each contact point along the contact line.
#[allow(
    clippy::too_many_lines,
    reason = "setbacks, then the paths per face, in one pass"
)]
fn corner_vertex(
    k: &dyn BrepKernel,
    s: &Shape,
    blends: &[Blend],
    users: [(usize, usize); 3],
    v: VertexId,
    want: Option<f64>,
) -> Option<([f64; 3], CornerSpec)> {
    struct Leg {
        u: Vec3,
        w: [Vec3; 2],
        d: f64,
        r: f64,
    }
    let (faces, vedges) = around(s, v);
    if faces.len() != 3 || vedges.len() != 3 {
        return None;
    }
    let edges: BTreeSet<EdgeId> = users.iter().map(|&(i, _)| blends[i].edge).collect();
    if edges != vedges {
        return None;
    }
    let p = s.vertex_point(v);
    let mut legs = Vec::with_capacity(3);
    for &(i, side) in &users {
        let b = &blends[i];
        let Spine::Line { eu, ev, .. } = b.corner.spine else {
            return None;
        };
        let u = leaving(&b.corner.spine, side == 0);
        let w = [0, 1].map(|j| eu * b.corner.a[j].x + ev * b.corner.a[j].y);
        legs.push(Leg {
            u,
            w,
            d: b.d,
            r: b.r,
        });
    }
    let scale = legs.iter().map(|l| l.d.max(l.r)).fold(0.0, f64::max);
    // Per face: the two legs on it (leg, face side), ordered so that the face sector runs from
    // the first leg's edge towards its `w`, and the sector angle.
    let mut on_face: Vec<OnFace> = Vec::with_capacity(3);
    let mut ext = [0.0_f64; 3];
    for &f in &faces {
        if !matches!(s.surface(f), Surface::Plane(_)) {
            return None;
        }
        let holders: Vec<(usize, usize)> = (0..3)
            .flat_map(|l| (0..2).map(move |side| (l, side)))
            .filter(|&(l, side)| blends[users[l].0].corner.faces[side] == f)
            .collect();
        let &[(li, si), (lj, sj)] = holders.as_slice() else {
            return None;
        };
        if li == lj {
            return None;
        }
        let (a, b) = (&legs[li], &legs[lj]);
        let (ui, wi, uj, wj) = (a.u, a.w[si], b.u, b.w[sj]);
        let alpha = {
            let t = uj.dot(wi).atan2(uj.dot(ui));
            if t < 0.0 { t + TAU } else { t }
        };
        // The second leg's `w` turns back into the sector.
        let back = ui * alpha.sin() - wi * alpha.cos();
        if wj.dot(back) < 0.999 || (alpha - PI).abs() < FLAT_FACE_ANGLE || alpha < MIN_ANGLE {
            return None;
        }
        if alpha < PI {
            let (sij, sji) = (ui.dot(wj), uj.dot(wi));
            if sij <= 1e-9 || sji <= 1e-9 {
                return None;
            }
            let cw = wi.dot(wj);
            for y in [0.0, a.d] {
                for c in [0.0, b.d] {
                    ext[li] = ext[li].max((c - y * cw) / sij);
                }
            }
            for y in [0.0, b.d] {
                for c in [0.0, a.d] {
                    ext[lj] = ext[lj].max((c - y * cw) / sji);
                }
            }
        }
        // The contact lines cross at K: along leg i at (d_j + d_i·cos α) / sin α, along leg j
        // at (d_i + d_j·cos α) / sin α. The path leaves each contact point towards K, so K
        // must lie short of both setbacks.
        let (sa, ca) = (alpha.sin(), alpha.cos());
        ext[li] = ext[li].max((b.d + a.d * ca) / sa);
        ext[lj] = ext[lj].max((a.d + b.d * ca) / sa);
        on_face.push((f, (li, si), (lj, sj), alpha));
    }
    let auto: [f64; 3] =
        [0, 1, 2].map(|l| (ext[l] * (1.0 + SETBACK_MARGIN)).max(MIN_SETBACK * legs[l].r));
    // SOL-21: a given setback applies to all three blends; it may not undercut KH-19's rule.
    let setback = match want {
        None => auto,
        Some(w)
            if w.is_finite() && w >= auto.iter().copied().fold(0.0, f64::max) * (1.0 - 1e-9) =>
        {
            [w; 3]
        }
        Some(_) => return None,
    };
    let mut cblends = Vec::with_capacity(3);
    for (l, &(i, _)) in users.iter().enumerate() {
        let b = &blends[i];
        let leg = &legs[l];
        let end = p + leg.u * setback[l];
        cblends.push(CornerBlend {
            r: b.r,
            setback: setback[l],
            end,
        });
    }
    let mut cfaces = Vec::with_capacity(3);
    for &(f, (li, si), (lj, sj), alpha) in &on_face {
        let (a, b) = (&legs[li], &legs[lj]);
        let (ui, wi, uj, wj) = (a.u, a.w[si], b.u, b.w[sj]);
        let ei = p + ui * setback[li];
        let ej = p + uj * setback[lj];
        let ai = ei + wi * a.d;
        let aj = ej + wj * b.d;
        // The in-face angle of `q` from the first leg's edge, in [0, 2π).
        let angle_of = |q: Point3| {
            let w = q - p;
            let t = w.dot(wi).atan2(w.dot(ui));
            if t < 0.0 { t + TAU } else { t }
        };
        // The path is the quadratic Bézier `a_i, K, a_j`, K where the contact lines cross: it
        // leaves each contact point along the contact line (square to the blend's end arc, so
        // the patch corners there are twist-compatible) and stays in the triangle.
        let x = (b.d + a.d * alpha.cos()) / alpha.sin();
        let kp = p + ui * x + wi * a.d;
        let ang = angle_of(kp);
        if !(x.is_finite() && (kp - p).length() <= 10.0 * scale && ang > 0.0 && ang < alpha) {
            return None;
        }
        let ctrl = [ai, kp, aj];
        let path = corner::bezier_points(&ctrl, PATH_SAMPLES);
        // The path stays off both open strips (beyond the setbacks) and inside the sector.
        for &q in &path {
            let off = q - p;
            let inside = |u: Vec3, ww: Vec3, sb: f64, d: f64| {
                off.dot(u) > sb * (1.0 + 1e-9) + 1e-9
                    && off.dot(ww) > 1e-9
                    && off.dot(ww) < d * (1.0 - 1e-9)
            };
            if inside(ui, wi, setback[li], a.d) || inside(uj, wj, setback[lj], b.d) {
                return None;
            }
            if off.length() > 1e-9 && angle_of(q) > alpha + 1e-9 {
                return None;
            }
        }
        // The path must leave both contact points towards the vertex, inside the face.
        let towards = |at: Point3, u: Vec3, sb: f64| (kp - at).dot(u) < -MIN_PATH_LEAD * sb;
        if !(towards(ai, ui, setback[li]) && towards(aj, uj, setback[lj])) {
            return None;
        }
        let mut polygon = vec![p, ei];
        polygon.extend(path.iter().copied());
        polygon.push(ej);
        let normal = face_normal(k, s, f, p)?;
        cfaces.push(CornerFace {
            face: f,
            normal,
            ctrl,
            polygon,
        });
    }
    let blends3: [CornerBlend; 3] = cblends.try_into().ok()?;
    let faces3: [CornerFace; 3] = cfaces.try_into().ok()?;
    Some((
        setback,
        CornerSpec {
            vertex: v,
            point: p,
            blends: blends3,
            faces: faces3,
            scale,
        },
    ))
}

/// KH-19: whether every corner region (the face part around the vertex that the patch
/// replaces) is free of the face's other edges.
fn corner_clear(k: &dyn BrepKernel, s: &Shape, c: &CornerSpec) -> bool {
    let spacing = 0.25
        * c.blends
            .iter()
            .map(|b| b.setback.min(b.r))
            .fold(f64::INFINITY, f64::min);
    let eps = 1e-7 * (1.0 + c.scale);
    for cf in &c.faces {
        let Some(&first) = cf.polygon.get(1) else {
            return false;
        };
        let x = (first - c.point).normalize_or_zero();
        let y = cf.normal.cross(x).normalize_or_zero();
        let flat: Vec<Vec2> = cf
            .polygon
            .iter()
            .map(|q| Vec2::new((*q - c.point).dot(x), (*q - c.point).dot(y)))
            .collect();
        for &e in s.face_edges(cf.face) {
            let [v0, v1] = s.edge_vertices(e);
            if v0 == c.vertex || v1 == c.vertex {
                continue;
            }
            let Some(pts) = edge_samples(k, s, e, spacing) else {
                return false;
            };
            for q in pts {
                let w = q - c.point;
                if w.dot(cf.normal).abs() > 1e-6 * (1.0 + c.scale) {
                    continue;
                }
                let q2 = Vec2::new(w.dot(x), w.dot(y));
                if corner::in_polygon(&flat, q2, eps) {
                    return false;
                }
            }
        }
    }
    true
}

/// Numbers the tangent chains (contours) in blend order.
fn contours(blends: &mut [Blend]) {
    let n = blends.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    for i in 0..n {
        for j in i + 1..n {
            let shared = (0..2).any(|si| {
                (0..2).any(|sj| {
                    blends[i].verts[si] == blends[j].verts[sj]
                        && blends[i].ends[si] == End::Exact
                        && blends[j].ends[sj] == End::Exact
                        && !blends[i].corner.spine.closed()
                })
            });
            if shared {
                let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                parent[a.max(b)] = a.min(b);
            }
        }
    }
    let mut ids: BTreeMap<usize, u32> = BTreeMap::new();
    for (i, b) in blends.iter_mut().enumerate() {
        let r = root(&mut parent, i);
        let next = u32::try_from(ids.len()).unwrap_or(u32::MAX);
        b.contour = *ids.entry(r).or_insert(next);
    }
}

/// Points along edge `e` of `s` at most `spacing` mm apart, or `None` for curves that cannot be
/// sampled here.
fn edge_samples(k: &dyn BrepKernel, s: &Shape, e: EdgeId, spacing: f64) -> Option<Vec<Point3>> {
    let (curve, t0, t1) = s.curve(e)?;
    let len = match &curve {
        Curve3::Line { .. } => (t1 - t0).abs(),
        Curve3::Circle { radius, .. } => radius * (t1 - t0).abs(),
        Curve3::Other => return None,
        _ => {
            k.sub_geom(
                s,
                SubShape {
                    kind: SubKind::Edge,
                    index: e.0,
                },
            )
            .ok()?
            .measure
        }
    };
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "clamped to 2..=MAX_SAMPLES"
    )]
    let n = ((len / spacing).ceil().max(2.0) as usize).min(MAX_SAMPLES);
    let mut out = Vec::with_capacity(n + 1);
    for i in 0..=n {
        #[allow(clippy::cast_precision_loss, reason = "n ≤ MAX_SAMPLES")]
        let t = t0 + (t1 - t0) * (i as f64) / (n as f64);
        out.push(curve.point_at(t)?);
    }
    Some(out)
}

/// The strip checks (module docs): every contact strip inside its face, no strip overlapping
/// another one on the same face away from a shared vertex. Returns the input faces the tools
/// may change.
fn strips(k: &dyn BrepKernel, s: &Shape, blends: &[Blend]) -> Option<BTreeSet<FaceId>> {
    let eps = 1e-6;
    let mut on_face: BTreeMap<FaceId, Vec<(usize, usize)>> = BTreeMap::new();
    for (i, b) in blends.iter().enumerate() {
        for side in 0..2 {
            on_face
                .entry(b.corner.faces[side])
                .or_default()
                .push((i, side));
        }
    }
    let shares_vertex = |a: &Blend, b: &Blend| a.verts.iter().any(|v| b.verts.contains(v));
    let mut allowed: BTreeSet<FaceId> = BTreeSet::new();
    for b in blends {
        allowed.extend(b.corner.faces);
        for v in b.verts {
            allowed.extend(around(s, v).0);
        }
    }
    for (&f, users) in &on_face {
        let spacing = users
            .iter()
            .map(|&(i, _)| blends[i].d)
            .fold(f64::INFINITY, f64::min)
            * 0.25;
        for &(i, side) in users {
            let b = &blends[i];
            let near: BTreeSet<EdgeId> = b
                .verts
                .iter()
                .flat_map(|v| s.vertex_edges(*v).iter().copied())
                .collect();
            for &x in s.face_edges(f) {
                if x == b.edge || s.is_seam(x, f) || near.contains(&x) {
                    continue;
                }
                let pts = edge_samples(k, s, x, spacing)?;
                if pts.iter().any(|p| b.in_strip(side, *p, eps)) {
                    return None;
                }
                // An edge on the contact line (the face is consumed whole): its other face meets
                // the blend there.
                if pts
                    .iter()
                    .all(|p| b.on_contact(side, *p, 1e-6 * (1.0 + b.d)))
                {
                    allowed.extend(s.edge_faces(x).iter().copied());
                }
            }
            for &(j, sj) in users {
                let o = &blends[j];
                if j == i || shares_vertex(b, o) {
                    continue;
                }
                let n =
                    ((o.corner.spine.length() / spacing).ceil().max(2.0) as usize).min(MAX_SAMPLES);
                let contact = o.contact(sj);
                if o.corner
                    .spine
                    .samples(n)
                    .any(|sigma| b.in_strip(side, o.corner.spine.at(sigma, contact), eps))
                {
                    return None;
                }
            }
        }
    }
    Some(allowed)
}

/// The tool of one blend: its cross-section (arc, then the two sides through the outer corner)
/// swept along the spine and past extended ends.
fn tool(k: &dyn BrepKernel, b: &Blend, ctx: &JobCtx) -> KResult<Shape> {
    let c = b.center();
    let (t1, t2, out) = (b.contact(0), b.contact(1), b.outer());
    let start = (t1 - c).y.atan2((t1 - c).x);
    let end = (t2 - c).y.atan2((t2 - c).x);
    let mut sweep = end - start;
    while sweep > PI {
        sweep -= TAU;
    }
    while sweep <= -PI {
        sweep += TAU;
    }
    let mid = c + rotate(t1 - c, 0.5 * sweep);
    let poly = [t1, mid, t2, out];
    let area: f64 = (0..4)
        .map(|i| cross2(poly[i], poly[(i + 1) % 4]))
        .sum::<f64>();
    let pt = |p: Vec2| amg_core::Point2::new(p.x, p.y);
    let line = |a: Vec2, b: Vec2| ProfileEdge2 {
        curve: Curve2d::Line { a: pt(a), b: pt(b) },
        tag: Tag(0),
    };
    let arc = |from: Vec2, sweep: f64| ProfileEdge2 {
        curve: Curve2d::Arc {
            center: pt(c),
            radius: b.r,
            start_angle: (from - c).y.atan2((from - c).x),
            sweep,
        },
        tag: Tag(1),
    };
    let edges = if area > 0.0 {
        vec![arc(t1, sweep), line(t2, out), line(out, t1)]
    } else {
        vec![line(t1, out), line(out, t2), arc(t2, -sweep)]
    };
    let spine = &b.corner.spine;
    let (lo, hi) = spine.range();
    let ext = |e: End| match e {
        End::Extended { by, .. } => by,
        End::Setback { by } => -by,
        End::Exact | End::None => 0.0,
    };
    let (m0, m1) = (ext(b.ends[0]), ext(b.ends[1]));
    let sigma0 = lo - m0 * spine.per_mm();
    let (origin, eu, ev, _) = spine.frame(sigma0);
    let plane = Plane {
        origin,
        x: Dir3::new_unchecked(eu),
        y: Dir3::new_unchecked(ev),
        normal: Dir3::new_unchecked(eu.cross(ev).normalize()),
    };
    let profile = PlanarProfile {
        plane,
        outer: Loop2 { edges },
        holes: Vec::new(),
    };
    let face = k
        .make_planar_faces(&[profile], &Tolerance::DEFAULT)?
        .into_iter()
        .next()
        .ok_or_else(|| op_failed("no tool profile face"))?
        .face;
    ctx.checkpoint()?;
    let swept = match *spine {
        Spine::Line { t, .. } => k.prism(
            &face,
            &PrismExtent::Vector(t * (hi - lo + m0 + m1)),
            &PrismOpts {
                taper: 0.0,
                merge_coplanar: false,
            },
            ctx,
        )?,
        Spine::Circle {
            c: centre,
            n,
            closed,
            ..
        } => {
            let angle = if closed { TAU } else { hi - lo };
            k.revol(
                &face,
                &Line3 {
                    point: centre,
                    dir: Dir3::new_unchecked(n),
                },
                angle,
                ctx,
            )?
        }
    };
    Ok(swept.shape)
}

fn op_failed(message: &str) -> KernelError {
    KernelError::OpFailed {
        op: "fillet",
        message: format!("analytic fast path: {message}"),
        offending: Vec::new(),
    }
}

/// What a fast-path run gave: the result and the fuzzy value it needed.
pub(crate) struct Built {
    pub result: OpResult,
    pub fuzzy: f64,
}

/// Builds the plan's fillet: tools, then the booleans at each rung of `ladder` (0 first) until
/// the result passes `accept` and the fast path's own checks.
pub(crate) fn build(
    k: &dyn BrepKernel,
    s: &Shape,
    plan: &Plan,
    ladder: &[f64],
    patch: PatchKind,
    accept: &dyn Fn(&Shape) -> Result<(), String>,
    ctx: &JobCtx,
) -> KResult<Built> {
    let mut cut_tools: Vec<(usize, Shape)> = Vec::new();
    let mut fuse_tools: Vec<(usize, Shape)> = Vec::new();
    for (i, b) in plan.blends.iter().enumerate() {
        let t = tool(k, b, ctx)?;
        if b.convex() {
            cut_tools.push((i, t));
        } else {
            fuse_tools.push((i, t));
        }
    }
    let mut last = op_failed("no fuzzy rung was tried");
    for &fuzzy in ladder {
        ctx.checkpoint()?;
        let tried = attempt(k, s, plan, &cut_tools, &fuse_tools, fuzzy, ctx).and_then(|r| {
            if plan.corners.is_empty() {
                Ok(r)
            } else {
                corner::finish(k, &r, &plan.corners, patch, plan.check_patches, ctx)
            }
        });
        match tried {
            Ok(result) => match accept(&result.shape) {
                Ok(()) => return Ok(Built { result, fuzzy }),
                Err(why) => last = op_failed(&why),
            },
            Err(e @ (KernelError::Cancelled | KernelError::BackendUnavailable)) => return Err(e),
            Err(e) => last = e,
        }
    }
    Err(last)
}

#[allow(
    clippy::too_many_lines,
    reason = "booleans, checks and the history in one pass"
)]
fn attempt(
    k: &dyn BrepKernel,
    s: &Shape,
    plan: &Plan,
    cut_tools: &[(usize, Shape)],
    fuse_tools: &[(usize, Shape)],
    fuzzy: f64,
    ctx: &JobCtx,
) -> KResult<OpResult> {
    let opts = BoolOpts {
        fuzzy,
        ..BoolOpts::default()
    };
    // Operand j ≥ 1 of the composed history → blend index.
    let mut tool_of: Vec<usize> = Vec::new();
    let mut current: Option<OpResult> = None;
    if !cut_tools.is_empty() {
        let tools: Vec<Shape> = cut_tools.iter().map(|(_, t)| t.clone()).collect();
        current = Some(k.boolean(BoolOp::Cut, std::slice::from_ref(s), &tools, &opts, ctx)?);
        tool_of.extend(cut_tools.iter().map(|(i, _)| *i));
    }
    if !fuse_tools.is_empty() {
        let tools: Vec<Shape> = fuse_tools.iter().map(|(_, t)| t.clone()).collect();
        let object = current
            .as_ref()
            .map_or_else(|| s.clone(), |c| c.shape.clone());
        let fused = k.boolean(BoolOp::Fuse, &[object], &tools, &opts, ctx)?;
        current = Some(match current {
            Some(pre) => OpResult {
                history: pre.history.compose(&fused.history),
                shape: fused.shape,
                warnings: pre.warnings.into_iter().chain(fused.warnings).collect(),
            },
            None => fused,
        });
        tool_of.extend(fuse_tools.iter().map(|(i, _)| *i));
    }
    let mut out = current.ok_or_else(|| op_failed("no tools"))?;
    if out.shape.solids().len() != 1 {
        return Err(op_failed("the booleans did not give one solid"));
    }
    // Only the faces the plan allows may change.
    for f in s.faces() {
        if plan.allowed.contains(&f) {
            continue;
        }
        let input = InputSub {
            operand: 0,
            sub: SubShape {
                kind: SubKind::Face,
                index: f.0,
            },
        };
        let mut rel = out.history.of_input(input);
        if !matches!((rel.next(), rel.next()), (Some(Relation::Kept(_)), None)) {
            return Err(op_failed(&format!(
                "a tool reached face {} outside the blend",
                f.0
            )));
        }
    }
    // Coplanar caps of concave tools leave split faces: merge them, but never two input faces.
    if !fuse_tools.is_empty() {
        let unified = k.unify_same_domain(&out.shape, &UnifyOpts::default())?;
        out = OpResult {
            history: out.history.compose(&unified.history),
            shape: unified.shape,
            warnings: out.warnings.into_iter().chain(unified.warnings).collect(),
        };
        for o in out.shape.faces() {
            let sub = SubShape {
                kind: SubKind::Face,
                index: o.0,
            };
            let inputs = out
                .history
                .sources_of(sub)
                .into_iter()
                .filter(|(i, _)| i.operand == 0 && i.sub.kind == SubKind::Face)
                .count();
            if inputs > 1 {
                return Err(op_failed("two input faces would merge"));
            }
        }
    }
    out.history = fillet_history(&out.history, plan, &tool_of, &out.shape);
    if let Err(e) = out.history.order_splits(&out.shape) {
        tracing::debug!("analytic fillet: split order not applied: {e}");
    }
    Ok(out)
}

/// The booleans' history rewritten as a fillet's: operand 0 only; whatever a tool alone
/// produced is `Generated` from its edge, and its curved faces get the `FilletBlend` role.
fn fillet_history(
    h: &ShapeHistory,
    plan: &Plan,
    tool_of: &[usize],
    result: &Shape,
) -> ShapeHistory {
    let mut from_input: BTreeSet<SubShape> = BTreeSet::new();
    for (input, rel) in &h.entries {
        if input.operand == 0 {
            from_input.extend(outputs(rel).iter().copied());
        }
    }
    let mut generated: BTreeMap<EdgeId, BTreeSet<SubShape>> = BTreeMap::new();
    for (input, rel) in &h.entries {
        let Some(&bi) = (input.operand as usize)
            .checked_sub(1)
            .and_then(|j| tool_of.get(j))
        else {
            continue;
        };
        let edge = plan.blends[bi].edge;
        for o in outputs(rel) {
            if !from_input.contains(o) {
                generated.entry(edge).or_default().insert(*o);
            }
        }
    }
    let mut entries: Vec<(InputSub, Relation)> = h
        .entries
        .iter()
        .filter(|(i, r)| {
            i.operand == 0
                && !(matches!(r, Relation::Deleted)
                    && i.sub.kind == SubKind::Edge
                    && generated.contains_key(&EdgeId(i.sub.index)))
        })
        .cloned()
        .collect();
    let mut roles: Vec<(SubShape, OpRole)> = Vec::new();
    for (edge, outs) in &generated {
        entries.push((
            InputSub {
                operand: 0,
                sub: SubShape {
                    kind: SubKind::Edge,
                    index: edge.0,
                },
            },
            Relation::Generated(outs.iter().copied().collect()),
        ));
        let contour = plan
            .blends
            .iter()
            .find(|b| b.edge == *edge)
            .map_or(0, |b| b.contour);
        for o in outs {
            if o.kind == SubKind::Face
                && matches!(
                    result.surface(FaceId(o.index)),
                    Surface::Cylinder { .. } | Surface::Torus { .. } | Surface::Cone { .. }
                )
            {
                roles.push((*o, OpRole::FilletBlend { contour }));
            }
        }
    }
    entries.sort_by_key(|(i, _)| *i);
    roles.sort_by_key(|(o, _)| *o);
    ShapeHistory {
        entries,
        roles,
        tags: Vec::new(),
        operand_counts: h.operand_counts.first().copied().into_iter().collect(),
    }
}

fn outputs(r: &Relation) -> &[SubShape] {
    match r {
        Relation::Modified(o) | Relation::Generated(o) => o,
        Relation::Kept(o) => std::slice::from_ref(o),
        Relation::Deleted => &[],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn blend_2d(alpha: f64, r: f64) -> Blend {
        let a1 = Vec2::new(1.0, 0.0);
        let a2 = rotate(a1, alpha);
        let corner = Corner {
            spine: Spine::Line {
                e0: Point3::ZERO,
                t: Vec3::Z,
                len: 1.0,
                eu: Vec3::X,
                ev: Vec3::Y,
            },
            faces: [FaceId(0), FaceId(1)],
            a: [a1, a2],
            alpha,
            bisector: rotate(a1, 0.5 * alpha),
        };
        let convex = alpha < PI;
        let (gamma, bc) = if convex {
            (0.5 * alpha, corner.bisector)
        } else {
            (0.5 * (TAU - alpha), -corner.bisector)
        };
        Blend {
            edge: EdgeId(0),
            r,
            d: r / gamma.tan(),
            h: r,
            bc,
            gamma,
            corner,
            verts: [VertexId(0), VertexId(1)],
            ends: [End::Exact; 2],
            contour: 0,
        }
    }

    #[test]
    fn right_angle_section_is_the_quarter_round_remainder() {
        let b = blend_2d(0.5 * PI, 2.0);
        let (area, c) = b.section();
        assert!((area - 4.0 * (1.0 - PI / 4.0)).abs() < 1e-14, "{area}");
        // Centroid of the spandrel: r(10 − 3π)/(12 − 3π) from the corner along each axis.
        let expect = 2.0 * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
        assert!(
            (c.x - expect).abs() < 1e-12 && (c.y - expect).abs() < 1e-12,
            "{c:?}"
        );
        assert!((b.d - 2.0).abs() < 1e-14);
    }

    #[test]
    fn concave_section_mirrors_the_convex_one() {
        let convex = blend_2d(0.5 * PI, 1.0);
        let concave = blend_2d(1.5 * PI, 1.0);
        assert!((convex.section().0 - concave.section().0).abs() < 1e-14);
        assert!((concave.d - 1.0).abs() < 1e-12);
        // The ball sits in the air sector, opposite the material bisector.
        assert!(concave.center().dot(concave.corner.bisector) < 0.0);
    }

    #[test]
    fn near_flat_section_is_thin_and_positive() {
        let alpha = PI - 2f64.to_radians();
        let b = blend_2d(alpha, 5.0);
        let (area, _) = b.section();
        let gamma = 0.5 * alpha;
        let direct = 25.0 * (1.0 / gamma.tan() - (0.5 * PI - gamma));
        assert!(
            area > 0.0 && (area - direct).abs() <= 1e-12 * direct,
            "{area}"
        );
        assert!((b.d - 5.0 * 1f64.to_radians().tan()).abs() < 1e-12);
    }

    #[test]
    fn strip_test_is_strict() {
        let b = blend_2d(0.5 * PI, 1.0);
        // On face side 0 (the +x ray) at mid height.
        assert!(b.in_strip(0, Point3::new(0.5, 0.0, 0.5), 1e-6));
        assert!(
            !b.in_strip(0, Point3::new(1.0, 0.0, 0.5), 1e-6),
            "the contact line itself"
        );
        assert!(
            !b.in_strip(0, Point3::new(0.5, 0.0, 1.0), 1e-6),
            "the end section"
        );
        assert!(
            !b.in_strip(0, Point3::new(0.5, 0.3, 0.5), 1e-6),
            "off the face"
        );
        assert!(b.on_contact(0, Point3::new(1.0, 0.0, 0.2), 1e-6));
    }

    #[test]
    fn angles_wrap() {
        let a = Vec2::new(1.0, 0.0);
        assert!((ccw_angle(a, Vec2::new(0.0, 1.0)) - 0.5 * PI).abs() < 1e-15);
        assert!((ccw_angle(a, Vec2::new(0.0, -1.0)) - 1.5 * PI).abs() < 1e-15);
    }
}
