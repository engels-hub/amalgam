//! Sweep curves: kernel curve segments with arc length, trimming and chaining, and the
//! resolution of path and rail selections (sketch curves or body edges, with "chain"
//! selection, S04 SOL-10).
//!
//! - **Chain selection.** Picked sketch curves grow over the sketch's non-construction curves
//!   that share an end point, as long as exactly two curves meet there. Picked body edges grow
//!   over tangent-continuous edges ([`tangent_chain_edges`]).
//! - **Order.** The selected curves must form one open chain or one closed loop, in any pick
//!   order. An open chain starts at its end nearest to the first profile; a closed one starts
//!   at the junction (a single closed curve: the point) nearest to the profile and runs along
//!   the profile normal.

use std::f64::consts::TAU;

use amg_brep::geom::{BSplineCurveData, Curve3, CurveSeg, Tag};
use amg_brep::nurbs_conv::curve_seg_to_nurbs;
use amg_brep::{EdgeId, SubKind};
use amg_core::{Plane, Point2, Point3, Vec3};
use amg_doc::{BodyId, EntityRef, FeatureError, RecomputeCtx, SketchId, TopoKind};
use amg_nurbs::NurbsCurve3;
use amg_sketch::{Curve2, EntityId, Sketch};

use crate::construct::CurveEval;
use crate::construct::curves::FreeCurve;
use crate::solid::common::{input_solid, op_kernel, tangent_chain_edges};
use crate::solid::error::{SolidError, kerr};

/// Curves whose ends are closer than this meet (mm). B-rep edges meet within their vertex
/// tolerance, sketch curves exactly.
pub(crate) const GAP: f64 = 1e-4;
/// Sketch end points closer than this are joined by chain selection (mm).
const WELD: f64 = 1e-6;
/// Two edges are tangent for chain selection within this angle (rad).
const CHAIN_ANGLE: f64 = 1e-3;
/// Law samples per ellipse or spline of a path.
const LAW_SAMPLES: u32 = 64;
/// Quadrature intervals per segment for the area of a loop.
const AREA_INTERVALS: u32 = 64;

pub(crate) fn invalid(field: &'static str, msg: impl Into<String>) -> FeatureError {
    SolidError::Invalid {
        field,
        msg: msg.into(),
    }
    .into()
}

/// One curve segment, run from `seg.t0` to `seg.t1`, parameterised by arc length.
#[derive(Clone, Debug)]
pub(crate) struct Seg {
    /// The kernel segment (never a periodic B-spline).
    pub(crate) seg: CurveSeg,
    /// The free-form evaluator of ellipses and B-splines, over the increasing range.
    free: Option<FreeCurve>,
    length: f64,
}

impl Seg {
    /// The segment of `curve` from `t0` to `t1`, tagged `tag`.
    ///
    /// # Errors
    /// `Invalid { field }` for an unsupported or degenerate curve.
    pub(crate) fn new(
        curve: Curve3,
        t0: f64,
        t1: f64,
        tag: Tag,
        field: &'static str,
    ) -> Result<Seg, FeatureError> {
        let bad = |e: String| invalid(field, format!("a curve can't be used: {e}"));
        let mut seg = CurveSeg { curve, t0, t1, tag };
        // The wire builder takes no periodic B-splines: use the equivalent clamped piece.
        if matches!(&seg.curve, Curve3::BSpline(b) if b.periodic) {
            let n = curve_seg_to_nurbs(&seg).map_err(|e| bad(e.to_string()))?;
            let (a, b) = n.domain();
            seg = CurveSeg {
                curve: Curve3::BSpline(BSplineCurveData::from(&n)),
                t0: a,
                t1: b,
                tag,
            };
        }
        let (lo, hi) = (seg.t0.min(seg.t1), seg.t0.max(seg.t1));
        let (free, length) = match &seg.curve {
            Curve3::Line { .. } => (None, hi - lo),
            Curve3::Circle { radius, .. } => (None, radius * (hi - lo)),
            Curve3::Ellipse {
                frame,
                major_radius,
                minor_radius,
            } => {
                let c = FreeCurve::ellipse(*frame, *major_radius, *minor_radius, lo, hi)
                    .map_err(|e| bad(e.to_string()))?;
                let l = c.length();
                (Some(c), l)
            }
            Curve3::BSpline(b) => {
                let n = NurbsCurve3::try_from(b).map_err(|e| bad(e.to_string()))?;
                let c = FreeCurve::nurbs(n, lo, hi).map_err(|e| bad(e.to_string()))?;
                let l = c.length();
                (Some(c), l)
            }
            Curve3::Other => {
                return Err(invalid(
                    field,
                    "offset, hyperbola and parabola curves can't be used in a sweep",
                ));
            }
        };
        if !(length.is_finite() && length > GAP) {
            return Err(invalid(field, "a curve has no length"));
        }
        Ok(Seg { seg, free, length })
    }

    /// Arc length, mm.
    pub(crate) fn length(&self) -> f64 {
        self.length
    }

    fn sign(&self) -> f64 {
        if self.seg.t1 < self.seg.t0 { -1.0 } else { 1.0 }
    }

    /// The curve parameter at arc length `s` from the segment's start.
    pub(crate) fn param(&self, s: f64) -> f64 {
        let s = s.clamp(0.0, self.length);
        match (&self.free, &self.seg.curve) {
            (Some(c), _) => {
                if self.sign() > 0.0 {
                    c.param_at_length(s)
                } else {
                    c.param_at_length(self.length - s)
                }
            }
            (None, Curve3::Circle { radius, .. }) => self.seg.t0 + self.sign() * s / radius,
            (None, _) => self.seg.t0 + self.sign() * s,
        }
    }

    /// How far along the curve's parameter range arc length `s` is, 0 to 1.
    fn param_fraction(&self, s: f64) -> f64 {
        (self.param(s) - self.seg.t0) / (self.seg.t1 - self.seg.t0)
    }

    /// The point and the derivative with respect to the curve parameter.
    fn eval(&self, t: f64) -> (Point3, Vec3) {
        match (&self.free, &self.seg.curve) {
            (Some(c), _) => (c.eval(t), c.d1(t)),
            (None, Curve3::Line { origin, dir }) => (*origin + dir.get() * t, dir.get()),
            (None, Curve3::Circle { frame, radius }) => {
                let (sin, cos) = t.sin_cos();
                let (x, y) = (frame.x.get(), frame.y.get());
                (
                    frame.origin + (x * cos + y * sin) * *radius,
                    (y * cos - x * sin) * *radius,
                )
            }
            // `new` builds an evaluator for every other class.
            (None, _) => (Point3::ZERO, Vec3::ZERO),
        }
    }

    /// The point at arc length `s`.
    pub(crate) fn point(&self, s: f64) -> Point3 {
        self.eval(self.param(s)).0
    }

    /// The unit tangent at arc length `s`, in the direction of travel.
    pub(crate) fn tangent(&self, s: f64) -> Vec3 {
        (self.eval(self.param(s)).1 * self.sign()).normalize_or_zero()
    }

    pub(crate) fn start(&self) -> Point3 {
        self.eval(self.seg.t0).0
    }

    pub(crate) fn end(&self) -> Point3 {
        self.eval(self.seg.t1).0
    }

    /// Whether the segment ends where it starts.
    fn is_loop(&self) -> bool {
        (self.start() - self.end()).length() <= GAP
    }

    pub(crate) fn reversed(&self) -> Seg {
        let mut r = self.clone();
        std::mem::swap(&mut r.seg.t0, &mut r.seg.t1);
        r
    }

    /// The first `s` mm of the segment.
    fn head(&self, s: f64, field: &'static str) -> Result<Seg, FeatureError> {
        Seg::new(
            self.seg.curve.clone(),
            self.seg.t0,
            self.param(s),
            self.seg.tag,
            field,
        )
    }
}

/// Segments in travel order, each starting where the previous one ends.
#[derive(Clone, Debug)]
pub(crate) struct Chain {
    pub(crate) segs: Vec<Seg>,
    /// `segs[i]` is selection item `order[i]`.
    pub(crate) order: Vec<usize>,
    pub(crate) closed: bool,
}

/// What a chain starts next to: the first profile.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Anchor {
    /// The profile plane.
    pub(crate) plane: Plane,
    /// The profile's centre.
    pub(crate) centre: Point3,
}

impl Anchor {
    /// Distance to the plane first (quantised, so rounding can't pick), then to the centre.
    fn key(&self, p: Point3) -> (f64, f64) {
        let d = (p - self.plane.origin).dot(self.plane.normal.get()).abs();
        ((d / GAP).round(), (p - self.centre).length())
    }

    fn nearer(&self, a: Point3, b: Point3) -> std::cmp::Ordering {
        let (ka, kb) = (self.key(a), self.key(b));
        ka.0.total_cmp(&kb.0).then(ka.1.total_cmp(&kb.1))
    }
}

/// A single closed circle or ellipse restarted at the point nearest `centre`.
fn restarted(s: &Seg, centre: Point3, field: &'static str) -> Result<Seg, FeatureError> {
    let (frame, a, b) = match &s.seg.curve {
        Curve3::Circle { frame, radius } => (frame, *radius, *radius),
        Curve3::Ellipse {
            frame,
            major_radius,
            minor_radius,
        } => (frame, *major_radius, *minor_radius),
        _ => return Ok(s.clone()),
    };
    let d = centre - frame.origin;
    let (u, v) = (d.dot(frame.x.get()) / a, d.dot(frame.y.get()) / b);
    if u.hypot(v) <= 1e-9 {
        return Ok(s.clone());
    }
    let t0 = v.atan2(u);
    Seg::new(
        s.seg.curve.clone(),
        t0,
        t0 + TAU * s.sign(),
        s.seg.tag,
        field,
    )
}

impl Chain {
    /// Orders `items` into one chain or loop, starting next to `anchor`.
    ///
    /// # Errors
    /// `Invalid { field }` when the curves branch or don't connect.
    pub(crate) fn order(
        items: &[Seg],
        anchor: &Anchor,
        field: &'static str,
    ) -> Result<Chain, FeatureError> {
        let n = items.len();
        if n == 0 {
            return Err(invalid(field, "select at least one curve"));
        }
        if n > 1 && items.iter().any(Seg::is_loop) {
            return Err(invalid(
                field,
                "a closed curve can't be chained with other curves",
            ));
        }
        let normal = anchor.plane.normal.get();
        if n == 1 && items[0].is_loop() {
            let mut s = restarted(&items[0], anchor.centre, field)?;
            if s.tangent(0.0).dot(normal) < -1e-9 {
                s = s.reversed();
            }
            return Ok(Chain {
                segs: vec![s],
                order: vec![0],
                closed: true,
            });
        }
        let near = |a: Point3, b: Point3| (a - b).length() <= GAP;
        // The items with an end at `p`.
        let at = |p: Point3| -> Vec<usize> {
            (0..n)
                .filter(|&i| near(items[i].start(), p) || near(items[i].end(), p))
                .collect()
        };
        let ends: Vec<(usize, Point3)> = (0..n)
            .flat_map(|i| [(i, items[i].start()), (i, items[i].end())])
            .collect();
        if ends.iter().any(|&(_, p)| at(p).len() > 2) {
            return Err(invalid(field, "the selected curves branch"));
        }
        let free: Vec<(usize, Point3)> = ends
            .iter()
            .copied()
            .filter(|&(_, p)| at(p).len() == 1)
            .collect();
        let closed = free.is_empty();
        let pool = if closed { &ends } else { &free };
        let &(first, from) = pool
            .iter()
            .min_by(|a, b| anchor.nearer(a.1, b.1))
            .ok_or_else(|| invalid(field, "the selected curves don't connect"))?;
        let oriented = |i: usize, p: Point3| {
            if near(items[i].start(), p) {
                items[i].clone()
            } else {
                items[i].reversed()
            }
        };
        let walk = |first: usize, from: Point3| {
            let mut used = vec![false; n];
            used[first] = true;
            let mut segs = vec![oriented(first, from)];
            let mut order = vec![first];
            while order.len() < n {
                let end = segs[segs.len() - 1].end();
                let Some(next) = at(end).into_iter().find(|&i| !used[i]) else {
                    break;
                };
                used[next] = true;
                segs.push(oriented(next, end));
                order.push(next);
            }
            (segs, order)
        };
        let (mut segs, mut order) = walk(first, from);
        if closed && segs[0].tangent(0.0).dot(normal) < -1e-9 {
            // The other way round from the same junction.
            let other = at(from).into_iter().find(|&i| i != first);
            if let Some(other) = other {
                (segs, order) = walk(other, from);
            }
        }
        if order.len() != n {
            return Err(invalid(
                field,
                "the selected curves don't form one connected chain",
            ));
        }
        Ok(Chain {
            segs,
            order,
            closed,
        })
    }

    /// Total arc length, mm.
    pub(crate) fn length(&self) -> f64 {
        self.segs.iter().map(Seg::length).sum()
    }

    /// The first `s` mm of the chain.
    pub(crate) fn head(&self, s: f64, field: &'static str) -> Result<Chain, FeatureError> {
        let mut segs = Vec::new();
        let mut order = Vec::new();
        let mut done = 0.0;
        for (seg, &i) in self.segs.iter().zip(&self.order) {
            let left = s - done;
            if left <= GAP {
                break;
            }
            if left >= seg.length() - GAP {
                segs.push(seg.clone());
            } else {
                segs.push(seg.head(left, field)?);
            }
            order.push(i);
            done += seg.length();
        }
        if segs.is_empty() {
            return Err(invalid(field, "the swept length is too short"));
        }
        let closed = self.closed && s >= self.length() - GAP;
        Ok(Chain {
            segs,
            order,
            closed,
        })
    }

    /// The point at arc length `s`.
    pub(crate) fn point(&self, s: f64) -> Point3 {
        let mut rest = s;
        for (i, seg) in self.segs.iter().enumerate() {
            if rest <= seg.length() || i + 1 == self.segs.len() {
                return seg.point(rest);
            }
            rest -= seg.length();
        }
        Point3::ZERO
    }

    /// A pipe law that runs linearly in arc length from `from` to `to`, as the kernel takes
    /// it: `(t, value)` with `t` in OCCT's parameter of the wire, which gives every edge a
    /// share equal to its length and follows the edge's own parameter inside it. Lines and
    /// circles need no samples in between.
    pub(crate) fn arc_law(&self, from: f64, to: f64) -> Vec<(f64, f64)> {
        let total = self.length();
        if self.segs.iter().all(|s| s.free.is_none()) {
            return vec![(0.0, from), (1.0, to)];
        }
        let mut out = vec![(0.0, from)];
        let mut done = 0.0;
        for seg in &self.segs {
            let n = if seg.free.is_some() { LAW_SAMPLES } else { 1 };
            for i in 1..=n {
                let f = f64::from(i) / f64::from(n);
                let s = seg.length() * f;
                let inside = if i == n { 1.0 } else { seg.param_fraction(s) };
                let t = (done + seg.length() * inside) / total;
                out.push((t, from + (to - from) * (done + s) / total));
            }
            done += seg.length();
        }
        if let Some(last) = out.last_mut() {
            *last = (1.0, to);
        }
        out
    }

    /// The kernel segments, tagged with their position in the chain.
    pub(crate) fn kernel_segs(&self) -> Vec<CurveSeg> {
        self.segs
            .iter()
            .enumerate()
            .map(|(i, s)| CurveSeg {
                tag: Tag(i as u64),
                ..s.seg.clone()
            })
            .collect()
    }

    /// `(signed area, perimeter)` of a closed loop seen against `plane`.
    pub(crate) fn area_perimeter(&self, plane: &Plane) -> (f64, f64) {
        let (x, y) = (plane.x.get(), plane.y.get());
        let uv = |p: Point3| Point2::new((p - plane.origin).dot(x), (p - plane.origin).dot(y));
        let mut area = 0.0;
        for seg in &self.segs {
            let h = seg.length() / f64::from(AREA_INTERVALS);
            // ½∮(u dv − v du) over arc length, 3-point Gauss per interval.
            let node = (0.6_f64).sqrt();
            for i in 0..AREA_INTERVALS {
                let mid = (f64::from(i) + 0.5) * h;
                for (offset, w) in [(-node, 5.0 / 9.0), (0.0, 8.0 / 9.0), (node, 5.0 / 9.0)] {
                    let s = mid + offset * h / 2.0;
                    let p = uv(seg.point(s));
                    let t = seg.tangent(s);
                    let (du, dv) = (t.dot(x), t.dot(y));
                    area += 0.5 * (p.x * dv - p.y * du) * w * h / 2.0;
                }
            }
        }
        (area, self.length())
    }
}

/// Splits closed profile boundaries into loops (any edge order).
///
/// # Errors
/// `Invalid { field: "profiles" }` when the edges don't close up.
pub(crate) fn loops(items: &[Seg], anchor: &Anchor) -> Result<Vec<Chain>, FeatureError> {
    let near = |a: Point3, b: Point3| (a - b).length() <= GAP;
    let n = items.len();
    let mut used = vec![false; n];
    let mut out = Vec::new();
    for first in 0..n {
        if used[first] {
            continue;
        }
        used[first] = true;
        let mut group = vec![first];
        let mut i = 0;
        while i < group.len() {
            let a = &items[group[i]];
            let (s, e) = (a.start(), a.end());
            for j in 0..n {
                let b = &items[j];
                if !used[j]
                    && !a.is_loop()
                    && !b.is_loop()
                    && [s, e]
                        .iter()
                        .any(|&p| near(p, b.start()) || near(p, b.end()))
                {
                    used[j] = true;
                    group.push(j);
                }
            }
            i += 1;
        }
        let segs: Vec<Seg> = group.iter().map(|&g| items[g].clone()).collect();
        let chain = if segs.len() == 1 && segs[0].is_loop() {
            // A closed profile edge keeps its own start.
            Chain {
                segs,
                order: vec![0],
                closed: true,
            }
        } else {
            Chain::order(&segs, anchor, "profiles")?
        };
        if !chain.closed {
            return Err(invalid("profiles", "a profile boundary is not closed"));
        }
        out.push(chain);
    }
    Ok(out)
}

/// One selected path or rail curve.
#[derive(Clone, Debug)]
pub(crate) struct Pick {
    pub(crate) seg: Seg,
    /// The body edge, for an edge pick.
    pub(crate) edge: Option<(BodyId, EdgeId)>,
    /// `Some` for a sketch curve: its place in the path's sketch-id order.
    pub(crate) sketch: Option<(SketchId, EntityId)>,
}

/// A sketch curve in world space.
fn sketch_seg(
    plane: &Plane,
    curve: &Curve2,
    tag: Tag,
    field: &'static str,
) -> Result<Seg, FeatureError> {
    let world = |p: Point2| plane.to_world(p);
    let turned = |c: Point2, angle: f64| -> Result<Plane, FeatureError> {
        let (sin, cos) = angle.sin_cos();
        let x = plane.x.get() * cos + plane.y.get() * sin;
        Plane::from_normal_x(world(c), plane.normal, x, &amg_core::Tolerance::DEFAULT)
            .map_err(|e| invalid(field, format!("a curve can't be used: {e}")))
    };
    match curve {
        Curve2::Line(l) => {
            let (a, b) = (world(l.a), world(l.b));
            let d = b - a;
            let dir = amg_core::Dir3::new(d, &amg_core::Tolerance::DEFAULT)
                .ok_or_else(|| invalid(field, "a curve has no length"))?;
            Seg::new(Curve3::Line { origin: a, dir }, 0.0, d.length(), tag, field)
        }
        Curve2::Circle(c) => Seg::new(
            Curve3::Circle {
                frame: turned(c.center, 0.0)?,
                radius: c.radius,
            },
            0.0,
            TAU,
            tag,
            field,
        ),
        Curve2::Arc(a) => Seg::new(
            Curve3::Circle {
                frame: turned(a.center, 0.0)?,
                radius: a.radius,
            },
            a.start_angle,
            a.start_angle + a.sweep,
            tag,
            field,
        ),
        Curve2::Ellipse(e) => Seg::new(
            Curve3::Ellipse {
                frame: turned(e.center, e.major.y.atan2(e.major.x))?,
                major_radius: e.major.length(),
                minor_radius: e.minor_radius,
            },
            e.t0,
            e.t1,
            tag,
            field,
        ),
        Curve2::BSpline(b) => {
            let mut knots: Vec<f64> = Vec::new();
            let mut mults: Vec<u32> = Vec::new();
            for &k in b.knots() {
                match knots.last() {
                    Some(&last) if last.to_bits() == k.to_bits() => {
                        if let Some(m) = mults.last_mut() {
                            *m += 1;
                        }
                    }
                    _ => {
                        knots.push(k);
                        mults.push(1);
                    }
                }
            }
            let (t0, t1) = curve.param_range();
            Seg::new(
                Curve3::BSpline(BSplineCurveData {
                    degree: u8::try_from(b.degree()).unwrap_or(u8::MAX),
                    knots,
                    mults,
                    poles: b.poles().iter().map(|&p| world(p)).collect(),
                    weights: b.is_rational().then(|| b.weights().to_vec()),
                    periodic: false,
                }),
                t0,
                t1,
                tag,
                field,
            )
        }
    }
}

/// The seeds plus every non-construction curve connected to them through points where exactly
/// two curves end.
fn sketch_chain(sketch: &Sketch, seeds: &[EntityId]) -> Vec<EntityId> {
    let ends: Vec<(EntityId, [Point2; 2])> = sketch
        .entities()
        .filter(|(id, e)| !e.construction || seeds.contains(id))
        .filter_map(|(id, _)| {
            let c = sketch.curve(id)?;
            let (t0, t1) = c.param_range();
            let (a, b) = (c.eval(t0), c.eval(t1));
            ((a - b).length() > WELD).then_some((id, [a, b]))
        })
        .collect();
    let mut out = seeds.to_vec();
    let mut i = 0;
    while i < out.len() {
        let here = ends.iter().find(|(id, _)| *id == out[i]).map(|(_, p)| *p);
        for p in here.into_iter().flatten() {
            let meeting: Vec<EntityId> = ends
                .iter()
                .filter(|(_, q)| q.iter().any(|&q| (q - p).length() <= WELD))
                .map(|(id, _)| *id)
                .collect();
            if meeting.len() == 2 {
                for id in meeting {
                    if !out.contains(&id) {
                        out.push(id);
                    }
                }
            }
        }
        i += 1;
    }
    out
}

/// The curves of `refs` (sketch curves and body edges), grown by chain selection when `chain`.
/// Picks come out in reference order, grown curves after the picked ones.
///
/// # Errors
/// `Invalid { field }` for an unsupported reference or curve; reference resolution errors.
pub(crate) fn resolve_curves(
    ctx: &RecomputeCtx<'_>,
    refs: &[EntityRef],
    chain: bool,
    field: &'static str,
) -> Result<Vec<Pick>, FeatureError> {
    let mut curves: Vec<(SketchId, Vec<EntityId>)> = Vec::new();
    let mut edges: Vec<(BodyId, Vec<EdgeId>)> = Vec::new();
    for r in refs {
        match r {
            EntityRef::SketchCurve { sketch, curve } => {
                let id = u32::try_from(curve.0)
                    .map(EntityId)
                    .map_err(|_| invalid(field, "unknown sketch curve"))?;
                let slot = match curves.iter().position(|(s, _)| s == sketch) {
                    Some(i) => i,
                    None => {
                        curves.push((*sketch, Vec::new()));
                        curves.len() - 1
                    }
                };
                if !curves[slot].1.contains(&id) {
                    curves[slot].1.push(id);
                }
            }
            EntityRef::Topo(t) if t.kind == TopoKind::Edge => {
                let found = ctx.resolve(t).inspect_err(|_| {
                    ctx.highlight([r.clone()]);
                })?;
                let slot = match edges.iter().position(|(b, _)| *b == found.body) {
                    Some(i) => i,
                    None => {
                        edges.push((found.body, Vec::new()));
                        edges.len() - 1
                    }
                };
                if !edges[slot].1.contains(&EdgeId(found.index)) {
                    edges[slot].1.push(EdgeId(found.index));
                }
            }
            _ => {
                ctx.highlight([r.clone()]);
                return Err(invalid(field, "select sketch curves or body edges"));
            }
        }
    }
    let mut out = Vec::new();
    for (sketch, mut ids) in curves {
        let g = ctx.sketch(sketch)?;
        if chain {
            ids = sketch_chain(&g.sketch, &ids);
        }
        for id in ids {
            let curve = g
                .sketch
                .curve(id)
                .ok_or_else(|| invalid(field, "a selected sketch curve no longer exists"))?;
            out.push(Pick {
                seg: sketch_seg(&g.plane, &curve, Tag(0), field)?,
                edge: None,
                sketch: Some((sketch, id)),
            });
        }
    }
    let k = op_kernel(ctx);
    for (body, mut ids) in edges {
        let (shape, _) = input_solid(ctx, body)?;
        if chain {
            ids = tangent_chain_edges(k, shape, &ids, CHAIN_ANGLE).map_err(kerr)?;
        }
        for e in ids {
            if e.0 >= shape.count(SubKind::Edge) {
                return Err(invalid(field, "a selected edge no longer exists"));
            }
            let (curve, t0, t1) = shape
                .curve(e)
                .ok_or_else(|| invalid(field, "a selected edge has no curve"))?;
            out.push(Pick {
                seg: Seg::new(curve, t0, t1, Tag(0), field)?,
                edge: Some((body, e)),
                sketch: None,
            });
        }
    }
    if out.is_empty() {
        return Err(invalid(field, "select at least one curve"));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_core::Dir3;

    fn line(a: [f64; 3], b: [f64; 3]) -> Seg {
        let (a, b) = (Point3::from_array(a), Point3::from_array(b));
        let dir = Dir3::new_unchecked((b - a).normalize());
        Seg::new(
            Curve3::Line { origin: a, dir },
            0.0,
            (b - a).length(),
            Tag(0),
            "path",
        )
        .unwrap()
    }

    fn anchor() -> Anchor {
        Anchor {
            plane: Plane::XY,
            centre: Point3::ZERO,
        }
    }

    #[test]
    fn chains_start_at_the_profile_in_any_pick_order() {
        // 0 → 10 up Z, then 20 along X; picked backwards and reversed.
        let items = [
            line([20.0, 0.0, 10.0], [0.0, 0.0, 10.0]),
            line([0.0, 0.0, 10.0], [0.0, 0.0, 0.0]),
        ];
        let c = Chain::order(&items, &anchor(), "path").unwrap();
        assert_eq!(c.order, vec![1, 0]);
        assert!(!c.closed);
        assert!((c.length() - 30.0).abs() < 1e-12);
        assert!((c.point(0.0) - Point3::ZERO).length() < 1e-12);
        assert!((c.point(15.0) - Point3::new(5.0, 0.0, 10.0)).length() < 1e-12);
        let half = c.head(15.0, "path").unwrap();
        assert_eq!(half.segs.len(), 2);
        assert!((half.length() - 15.0).abs() < 1e-12);
        let one = c.head(10.0, "path").unwrap();
        assert_eq!(one.segs.len(), 1);
    }

    #[test]
    fn branches_and_gaps_are_refused() {
        let a = line([0.0, 0.0, 0.0], [0.0, 0.0, 5.0]);
        let gap = line([0.0, 0.0, 6.0], [0.0, 0.0, 9.0]);
        let err = Chain::order(&[a.clone(), gap], &anchor(), "path").unwrap_err();
        assert!(err.to_string().contains("connected"), "{err}");
        let b = line([0.0, 0.0, 5.0], [1.0, 0.0, 5.0]);
        let c = line([0.0, 0.0, 5.0], [0.0, 1.0, 5.0]);
        let err = Chain::order(&[a, b, c], &anchor(), "path").unwrap_err();
        assert!(err.to_string().contains("branch"), "{err}");
    }

    #[test]
    fn a_full_circle_restarts_next_to_the_profile_and_runs_along_its_normal() {
        // A circle in the XZ plane through the origin, centre (10, 0, 0).
        let frame = Plane::from_normal_x(
            Point3::new(10.0, 0.0, 0.0),
            Dir3::Y,
            Vec3::X,
            &amg_core::Tolerance::DEFAULT,
        )
        .unwrap();
        let circle = Seg::new(
            Curve3::Circle {
                frame,
                radius: 10.0,
            },
            0.0,
            TAU,
            Tag(0),
            "path",
        )
        .unwrap();
        let c = Chain::order(&[circle], &anchor(), "path").unwrap();
        assert!(c.closed);
        assert!(c.point(0.0).length() < 1e-9, "{}", c.point(0.0));
        assert!(c.segs[0].tangent(0.0).z > 0.999);
        assert!((c.length() - TAU * 10.0).abs() < 1e-9);
    }

    #[test]
    fn loop_area_and_perimeter() {
        let pts = [[0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [0.0, 3.0]];
        let items: Vec<Seg> = (0..4)
            .map(|i| {
                let (a, b) = (pts[i], pts[(i + 1) % 4]);
                line([a[0], a[1], 0.0], [b[0], b[1], 0.0])
            })
            .collect();
        let l = loops(&items, &anchor()).unwrap();
        assert_eq!(l.len(), 1);
        let (a, p) = l[0].area_perimeter(&Plane::XY);
        assert!((a.abs() - 12.0).abs() < 1e-9, "{a}");
        assert!((p - 14.0).abs() < 1e-12);
    }
}
