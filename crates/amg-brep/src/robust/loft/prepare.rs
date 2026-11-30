//! The kernel-free core of KH-06's section preprocessing (stages in the `robust::loft` module
//! docs).
//!
//! Positions along a section are **arc-length fractions** (`0` = the section's current start,
//! `1` = its end; closed sections wrap). Splits and joins don't change a section's geometry or
//! length, so a fraction keeps naming the same point until the section is rotated or reversed,
//! and every such change updates the tracked fractions (mapping points).
//!
//! Matching works in one **global** fraction space shared by all sections: each section `s` has a
//! monotone piecewise-linear map `φ_s` from its own fractions to global ones through its matched
//! vertices. Without user mapping, neighbouring sections correspond at equal fractions from their
//! (aligned) starts; a mapped gap corresponds piecewise linearly through its mapping points.

use amg_core::{Point3, Tolerance, Vec3};
use amg_nurbs::NurbsCurve3;
use amg_nurbs::skin::Section;

use super::{
    HIGH_TWIST_DEG, LoftDiagnostics, LoftError, LoftWarning, MERGE_ANGLE, MapPoint, SNAP_FRACTION,
    SectionProblem,
};

/// Options of [`prepare_sections`].
#[derive(Clone, Debug, PartialEq)]
pub struct PrepareOpts {
    /// The loft loops back from the last section to the first.
    pub closed: bool,
    /// Merge tangent segment chains.
    pub merge_tangent_edges: bool,
    /// The merge angle, rad (default [`MERGE_ANGLE`]).
    pub merge_angle: f64,
    /// User correspondences.
    pub mapping: Vec<MapPoint>,
}

impl Default for PrepareOpts {
    fn default() -> Self {
        PrepareOpts {
            closed: false,
            merge_tangent_edges: true,
            merge_angle: MERGE_ANGLE,
            mapping: Vec::new(),
        }
    }
}

/// Samples per gap for the twist cost and the twist diagnostic.
const ALIGN_SAMPLES: usize = 64;
/// Two fractions closer than this name the same vertex.
const VERTEX_EPS: f64 = 1e-9;
/// A section direction is ambiguous when its vector area is below this times its extent².
const AMBIGUOUS_AREA: f64 = 1e-6;

/// Prepares lofting sections (the stages in the `robust::loft` module docs) without a kernel:
/// validates them, merges tangent chains, orients and aligns them, applies the user mapping and
/// matches their segment counts. Returns one section per input (chains with equal segment
/// counts, points unchanged) and the dialog diagnostics.
///
/// # Errors
/// [`LoftError::Section`] with the offending section's index (module docs of `robust::loft`).
pub fn prepare_sections(
    sections: &[Section],
    o: &PrepareOpts,
    tol: &Tolerance,
) -> Result<(Vec<Section>, LoftDiagnostics), LoftError> {
    let n = sections.len();
    let err = |section: usize, reason: SectionProblem| LoftError::Section { section, reason };
    let n_chains = sections
        .iter()
        .filter(|s| matches!(s, Section::Chain(_)))
        .count();
    if n < 2 || n_chains == 0 {
        return Err(err(n, SectionProblem::TooFew));
    }
    for (i, s) in sections.iter().enumerate() {
        if matches!(s, Section::Point(_)) && (o.closed || (i != 0 && i != n - 1)) {
            return Err(err(i, SectionProblem::PointNotAtEnd));
        }
    }
    let link = (10.0 * tol.linear).max(1e-9);

    // 1. Read the chains.
    let mut items: Vec<Item> = Vec::with_capacity(n);
    for (i, s) in sections.iter().enumerate() {
        items.push(match s {
            Section::Point(p) => Item::Point(*p),
            Section::Chain(segs) => Item::Chain(Box::new(Work::new(
                Chain::read(segs, link).map_err(|r| err(i, r))?,
                link,
            ))),
        });
    }
    // 2. Closed / open consistency.
    let mut first_closed = None;
    for (i, it) in items.iter().enumerate() {
        if let Item::Chain(w) = it {
            match first_closed {
                None => first_closed = Some(w.chain.closed),
                Some(c) if c != w.chain.closed => {
                    return Err(err(i, SectionProblem::MixedClosedOpen));
                }
                Some(_) => {}
            }
        }
    }
    // 3. Self-intersection of planar sections.
    for (i, it) in items.iter().enumerate() {
        if let Item::Chain(w) = it
            && w.geo.self_intersects(&w.table)
        {
            return Err(err(i, SectionProblem::SelfIntersecting));
        }
    }
    // 4. Tangent-chain merge (rotates closed chains to start at a corner).
    let tol_join = Tolerance {
        linear: link,
        angular: tol.angular,
    };
    for it in &mut items {
        if let Item::Chain(w) = it {
            let rot = w
                .chain
                .merge(o.merge_tangent_edges, o.merge_angle, &tol_join);
            w.to_input.rotate(rot);
            w.refresh();
        }
    }
    // 5. Orientation.
    orient(&mut items);
    // 6. Coincident neighbours.
    check_coincident(&items, o.closed, link)?;
    // 7. User mapping: hard split points.
    let pairs = mapping_points(&mut items, o, &tol_join)?;
    // 8. Start alignment of closed chains.
    align(&mut items, &pairs, &tol_join)?;
    // 9. Matching.
    let global = match_vertices(&mut items, &pairs)?;
    for (i, it) in items.iter_mut().enumerate() {
        if let Item::Chain(w) = it {
            // Splits keep every fraction, so the sample table stays valid.
            w.split_to(&global).map_err(|r| err(i, r))?;
        }
    }
    // 10. Diagnostics.
    let diagnostics = diagnose(&items, o.closed);
    let out = items
        .into_iter()
        .map(|it| match it {
            Item::Point(p) => Section::Point(p),
            Item::Chain(w) => Section::Chain(w.chain.segs),
        })
        .collect();
    Ok((out, diagnostics))
}

// ---------------------------------------------------------------------------------------------
// Chains

/// A section's segments with their arc lengths.
#[derive(Clone, Debug)]
struct Chain {
    segs: Vec<NurbsCurve3>,
    lens: Vec<f64>,
    closed: bool,
    /// Closed, one segment, G1 across its seam: the start can move anywhere.
    free_seam: bool,
}

fn len_tol(len: f64) -> f64 {
    (len * 1e-13).max(1e-15)
}

fn arc_len(c: &NurbsCurve3) -> f64 {
    // The control polygon bounds the length from above.
    let bound: f64 = c.poles().windows(2).map(|w| w[0].distance(w[1])).sum();
    c.arc_length(None, len_tol(bound))
}

/// `a` joined by `b`, each first given a parameter span equal to its arc length (`la`, `lb`).
/// `join` alone keeps each piece's own span (an arc's angle, a line's length), so two scaled
/// copies of a line + arc chain would be parametrised differently, and engines that pair
/// sections by parameter (OCCT's ruled `ThruSections`) would pair the wrong points.
fn join_by_length(
    a: &NurbsCurve3,
    la: f64,
    b: &NurbsCurve3,
    lb: f64,
    tol: &Tolerance,
) -> Result<NurbsCurve3, amg_nurbs::NurbsError> {
    let span = |c: &NurbsCurve3, l: f64| {
        let (t0, t1) = c.domain();
        if l > 0.0 && ((t1 - t0) - l).abs() > 1e-12 * l {
            c.reparametrized((t0, t0 + l))
        } else {
            c.clone()
        }
    };
    span(a, la).join(&span(b, lb), tol)
}

/// A straight, uniformly parametrised piece (non-rational degree 1).
fn is_line(c: &NurbsCurve3) -> bool {
    c.degree() == 1 && !c.is_rational()
}

fn tangent(c: &NurbsCurve3, at_end: bool) -> Option<Vec3> {
    let (a, b) = c.domain();
    let d = c.derivs(if at_end { b } else { a }, 1);
    let v = d.get(1).copied()?;
    let l = v.length();
    (l > 0.0 && l.is_finite()).then(|| v / l)
}

/// The angle between two unit vectors (accurate near 0).
fn angle(a: Vec3, b: Vec3) -> f64 {
    a.cross(b).length().atan2(a.dot(b))
}

fn g1(a: &NurbsCurve3, b: &NurbsCurve3, max_angle: f64) -> bool {
    match (tangent(a, true), tangent(b, false)) {
        (Some(x), Some(y)) => angle(x, y) <= max_angle,
        _ => false,
    }
}

impl Chain {
    /// Drops zero-length segments and checks connectivity.
    fn read(segs: &[NurbsCurve3], link: f64) -> Result<Chain, SectionProblem> {
        let mut kept = Vec::with_capacity(segs.len());
        let mut lens = Vec::with_capacity(segs.len());
        for s in segs {
            let l = arc_len(s);
            if !l.is_finite() {
                return Err(SectionProblem::ZeroLength);
            }
            if l > link {
                kept.push(s.clone());
                lens.push(l);
            }
        }
        // Connectivity over the original list (a dropped segment is a point).
        for w in segs.windows(2) {
            if w[0].end().distance(w[1].start()) > link {
                return Err(SectionProblem::NotConnected);
            }
        }
        if kept.is_empty() {
            return Err(SectionProblem::ZeroLength);
        }
        let closed = kept[0].start().distance(kept[kept.len() - 1].end()) <= link;
        let free_seam = false;
        Ok(Chain {
            segs: kept,
            lens,
            closed,
            free_seam,
        })
    }

    fn total(&self) -> f64 {
        self.lens.iter().sum()
    }

    /// The segment start fractions; open chains also end with `1`.
    fn fracs(&self) -> Vec<f64> {
        let total = self.total();
        let mut out = Vec::with_capacity(self.segs.len() + 1);
        let mut acc = 0.0;
        for l in &self.lens {
            out.push(acc / total);
            acc += l;
        }
        if !self.closed {
            out.push(1.0);
        }
        out
    }

    /// The vertex at `frac` (within [`VERTEX_EPS`]), if any.
    fn vertex_at(&self, frac: f64) -> Option<usize> {
        let fr = self.fracs();
        if self.closed && frac >= 1.0 - VERTEX_EPS {
            return Some(0);
        }
        fr.iter().position(|f| (f - frac).abs() <= VERTEX_EPS)
    }

    /// Splits at `frac` unless a vertex is there; returns the vertex index.
    fn split_at(&mut self, frac: f64) -> usize {
        if let Some(i) = self.vertex_at(frac) {
            return i;
        }
        let total = self.total();
        let target = frac * total;
        let mut acc = 0.0;
        let mut i = 0;
        while i + 1 < self.segs.len() && acc + self.lens[i] < target {
            acc += self.lens[i];
            i += 1;
        }
        let len = self.lens[i];
        let local = (target - acc).clamp(0.0, len);
        let seg = &self.segs[i];
        let t = seg.param_at_length(local, len_tol(total));
        match seg.split(t) {
            Ok((a, b)) => {
                // The pieces' lengths come from the split position (exact sum).
                let (la, lb) = (local, len - local);
                self.segs.splice(i..=i, [a, b]);
                self.lens.splice(i..=i, [la, lb]);
                self.free_seam = false;
                i + 1
            }
            // `t` is on an end of the segment: use that vertex.
            Err(_) if local < 0.5 * len => i,
            Err(_) => {
                if self.closed {
                    (i + 1) % self.segs.len()
                } else {
                    i + 1
                }
            }
        }
    }

    fn rotate_left(&mut self, k: usize) {
        self.segs.rotate_left(k);
        self.lens.rotate_left(k);
    }

    fn reverse(&mut self) {
        self.segs.reverse();
        for s in &mut self.segs {
            *s = s.reversed();
        }
        self.lens.reverse();
    }

    /// Makes the point at `frac` the start of a closed chain (a free seam moves there, other
    /// chains are split there unless a vertex is near); returns the fraction actually used.
    fn rotate_to(&mut self, frac: f64, tol: &Tolerance) -> f64 {
        let frac = frac.rem_euclid(1.0);
        let free = self.free_seam;
        let fr = self.fracs();
        let k = self.split_at(frac);
        let used = if k < fr.len() && self.segs.len() == fr.len() {
            fr[k]
        } else {
            frac
        };
        let used = if k == 0 { 0.0 } else { used };
        self.rotate_left(k);
        if free && self.segs.len() == 2 {
            // Rejoin across the old (G1) seam.
            if let Ok(j) = join_by_length(
                &self.segs[0],
                self.lens[0],
                &self.segs[1],
                self.lens[1],
                tol,
            ) {
                let l = self.lens[0] + self.lens[1];
                self.segs = vec![j];
                self.lens = vec![l];
                self.free_seam = true;
            }
        }
        used
    }

    /// Merges G1 joints; returns the rotation applied to a closed chain (its new start's old
    /// fraction).
    fn merge(&mut self, enabled: bool, max_angle: f64, tol: &Tolerance) -> f64 {
        let n = self.segs.len();
        if !self.closed {
            if enabled {
                self.merge_open(max_angle, tol);
            }
            return 0.0;
        }
        if !enabled || n == 1 {
            self.free_seam = n == 1 && g1(&self.segs[0], &self.segs[0], max_angle);
            return 0.0;
        }
        let corner = (0..n).find(|&j| !g1(&self.segs[(j + n - 1) % n], &self.segs[j], max_angle));
        match corner {
            Some(k) => {
                let rot = self.fracs()[k];
                self.rotate_left(k);
                self.merge_open(max_angle, tol);
                if k == 0 { 0.0 } else { rot }
            }
            None => {
                self.merge_open(max_angle, tol);
                self.free_seam = self.segs.len() == 1;
                0.0
            }
        }
    }

    fn merge_open(&mut self, max_angle: f64, tol: &Tolerance) {
        let mut segs: Vec<NurbsCurve3> = Vec::with_capacity(self.segs.len());
        let mut lens: Vec<f64> = Vec::with_capacity(self.segs.len());
        for (s, l) in self.segs.iter().zip(&self.lens) {
            if let (Some(prev), Some(pl)) = (segs.last_mut(), lens.last_mut())
                && g1(prev, s, max_angle)
                && let Ok(j) = join_by_length(prev, *pl, s, *l, tol)
            {
                *prev = j;
                *pl += l;
                continue;
            }
            segs.push(s.clone());
            lens.push(*l);
        }
        self.segs = segs;
        self.lens = lens;
    }
}

// ---------------------------------------------------------------------------------------------
// Sample tables and section geometry

/// Samples of a chain: a polyline of points on the curves (the self-intersection test) with the
/// arc length up to each sample, and where each sample is on which curve (exact lookups).
#[derive(Clone, Debug, Default)]
struct Table {
    pts: Vec<Point3>,
    cum: Vec<f64>,
    /// Per sample: (segment, parameter).
    at: Vec<(usize, f64)>,
    segs: Vec<NurbsCurve3>,
    /// `∫ C ds` over the chain (5-point Gauss per sample interval): the centroid times the
    /// length, independent of where the samples are.
    moment: Vec3,
}

impl Table {
    fn of(c: &Chain) -> Table {
        let mut pts = Vec::new();
        let mut cum = Vec::new();
        let mut at = Vec::new();
        let mut acc = 0.0;
        let mut moment = Vec3::ZERO;
        for (k, s) in c.segs.iter().enumerate() {
            // Samples within knot spans (Gauss rules lose accuracy across a knot).
            let (a, b) = s.domain();
            let knots: Vec<f64> = s
                .knots()
                .to_knots_mults(0.0)
                .0
                .into_iter()
                .filter(|u| *u >= a && *u <= b)
                .collect();
            let spans = knots.len().saturating_sub(1).max(1);
            let per = if is_line(s) {
                1
            } else {
                (64 / spans).clamp(2, 8)
            };
            // Each segment's start and interior points; the chain end is added below.
            for w in knots.windows(2) {
                for j in 0..per {
                    let t0 = w[0] + (w[1] - w[0]) * j as f64 / per as f64;
                    let t1 = w[0] + (w[1] - w[0]) * (j + 1) as f64 / per as f64;
                    pts.push(s.eval(t0));
                    cum.push(acc);
                    at.push((k, t0));
                    let (l, mo) = gauss_len_moment(s, t0, t1);
                    acc += l;
                    moment += mo;
                }
            }
        }
        if let Some(last) = c.segs.last() {
            pts.push(if c.closed { pts[0] } else { last.end() });
            cum.push(acc);
            at.push((c.segs.len() - 1, last.domain().1));
        }
        Table {
            pts,
            cum,
            at,
            segs: c.segs.clone(),
            moment,
        }
    }

    /// The point at arc-length fraction `f`: the parameter interpolated between the neighbouring
    /// samples, corrected by one Newton step on the arc length (5-point Gauss) and evaluated on
    /// the curve.
    fn at(&self, f: f64) -> Point3 {
        match self.param(f) {
            Some((k, t)) => self.segs[k].eval(t),
            None => self.pts.first().copied().unwrap_or(Point3::ZERO),
        }
    }

    /// The segment and parameter at arc-length fraction `f` (as [`Table::at`]).
    fn param(&self, f: f64) -> Option<(usize, f64)> {
        let total = self.cum.last().copied().unwrap_or(0.0);
        if self.pts.len() < 2 || total <= 0.0 {
            return None;
        }
        let target = f.clamp(0.0, 1.0) * total;
        let i = self
            .cum
            .partition_point(|&c| c < target)
            .clamp(1, self.pts.len() - 1);
        let (c0, c1) = (self.cum[i - 1], self.cum[i]);
        let w = if c1 > c0 {
            (target - c0) / (c1 - c0)
        } else {
            0.0
        };
        let (k, t0) = self.at[i - 1];
        let t1 = if self.at[i].0 == k {
            self.at[i].1
        } else {
            self.segs[k].domain().1
        };
        let seg = &self.segs[k];
        let t = t0 + w * (t1 - t0);
        // A straight piece runs at constant speed: already exact.
        if is_line(seg) {
            return Some((k, t));
        }
        let speed = |u: f64| seg.derivs(u, 1).get(1).map_or(0.0, |d| d.length());
        let len = gauss_len(&speed, t0, t);
        let v = speed(t);
        let t = if v > 0.0 {
            (t - (len - (target - c0)) / v).clamp(t0.min(t1), t0.max(t1))
        } else {
            t
        };
        Some((k, t))
    }
}

/// 5-point Gauss–Legendre nodes on `[-1, 1]`.
const GAUSS_X: [f64; 5] = [
    0.0,
    -0.538_469_310_105_683_1,
    0.538_469_310_105_683_1,
    -0.906_179_845_938_664,
    0.906_179_845_938_664,
];
/// Their weights.
const GAUSS_W: [f64; 5] = [
    0.568_888_888_888_888_9,
    0.478_628_670_499_366_5,
    0.478_628_670_499_366_5,
    0.236_926_885_056_189_1,
    0.236_926_885_056_189_1,
];

/// `∫ speed` over `[a, b]` by 5-point Gauss–Legendre.
fn gauss_len(speed: &dyn Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    let (h, m) = (0.5 * (b - a), 0.5 * (a + b));
    h * GAUSS_X
        .iter()
        .zip(GAUSS_W)
        .map(|(x, w)| w * speed(m + h * x))
        .sum::<f64>()
}

/// `(∫ |C'| dt, ∫ C |C'| dt)` over `[a, b]` (within one knot span) by 5-point Gauss–Legendre.
fn gauss_len_moment(c: &NurbsCurve3, a: f64, b: f64) -> (f64, Vec3) {
    let (h, m) = (0.5 * (b - a), 0.5 * (a + b));
    let (mut len, mut moment) = (0.0, Vec3::ZERO);
    for (x, w) in GAUSS_X.iter().zip(GAUSS_W) {
        let d = c.derivs(m + h * x, 1);
        if let (Some(p), Some(v)) = (d.first(), d.get(1)) {
            let sp = w * v.length();
            len += sp;
            moment += *p * sp;
        }
    }
    (len * h, moment * h)
}

/// Centroid, vector area, extent and plane of a chain.
#[derive(Clone, Copy, Debug)]
struct Geo {
    centroid: Point3,
    /// Newell vector area (open chains closed by their chord).
    area: Vec3,
    extent: f64,
    /// The plane normal when the chain is planar.
    plane: Option<Vec3>,
    closed: bool,
}

impl Geo {
    fn of(t: &Table, closed: bool, link: f64) -> Geo {
        let total = t.cum.last().copied().unwrap_or(0.0);
        let centroid = if total > 0.0 {
            t.moment / total
        } else {
            t.pts.first().copied().unwrap_or(Point3::ZERO)
        };
        let mut area = Vec3::ZERO;
        let m = t.pts.len();
        for i in 0..m {
            let a = t.pts[i] - centroid;
            let b = t.pts[(i + 1) % m] - centroid;
            area += a.cross(b) * 0.5;
        }
        let extent = t
            .pts
            .iter()
            .map(|p| p.distance(centroid))
            .fold(0.0, f64::max);
        // The plane: the vector area, or (a figure eight) the widest triangle with the centroid.
        let normal = if area.length() > AMBIGUOUS_AREA * extent * extent {
            Some(area.normalize())
        } else {
            let far = t
                .pts
                .iter()
                .copied()
                .max_by(|a, b| a.distance(centroid).total_cmp(&b.distance(centroid)));
            far.and_then(|f| {
                let u = f - centroid;
                let best = t
                    .pts
                    .iter()
                    .map(|p| u.cross(*p - centroid))
                    .max_by(|a, b| a.length().total_cmp(&b.length()))?;
                (best.length() > 1e-12 * extent * extent).then(|| best.normalize())
            })
        };
        let plane_tol = link + 1e-9 * extent;
        let plane = normal.filter(|nn| {
            t.pts
                .iter()
                .all(|p| (*p - centroid).dot(*nn).abs() <= plane_tol)
        });
        Geo {
            centroid,
            area,
            extent,
            plane,
            closed,
        }
    }

    fn ambiguous(&self) -> bool {
        self.area.length() <= AMBIGUOUS_AREA * self.extent * self.extent
    }

    /// The 2D crossing test in the section plane (planar sections only).
    fn self_intersects(&self, t: &Table) -> bool {
        let Some(nn) = self.plane else { return false };
        let u = nn.any_orthonormal_vector();
        let v = nn.cross(u);
        let q: Vec<[f64; 2]> = t
            .pts
            .iter()
            .map(|p| {
                let d = *p - self.centroid;
                [d.dot(u), d.dot(v)]
            })
            .collect();
        let m = q.len().saturating_sub(1); // edges i = (q[i], q[i + 1])
        if m < 3 {
            return false;
        }
        let eps = 1e-12 * self.extent * self.extent;
        let bx = |i: usize| {
            let (a, b) = (q[i], q[i + 1]);
            [
                a[0].min(b[0]),
                a[0].max(b[0]),
                a[1].min(b[1]),
                a[1].max(b[1]),
            ]
        };
        let boxes: Vec<[f64; 4]> = (0..m).map(bx).collect();
        let mut order: Vec<usize> = (0..m).collect();
        order.sort_by(|a, b| boxes[*a][0].total_cmp(&boxes[*b][0]));
        let adjacent = |i: usize, j: usize| {
            i.abs_diff(j) <= 1
                || (self.closed && ((i == 0 && j == m - 1) || (j == 0 && i == m - 1)))
        };
        for (oi, &i) in order.iter().enumerate() {
            for &j in &order[oi + 1..] {
                if boxes[j][0] > boxes[i][1] {
                    break;
                }
                if adjacent(i, j) || boxes[j][2] > boxes[i][3] || boxes[i][2] > boxes[j][3] {
                    continue;
                }
                if segments_meet(q[i], q[i + 1], q[j], q[j + 1], eps) {
                    return true;
                }
            }
        }
        false
    }
}

/// Whether 2D segments `ab` and `cd` cross or touch (an end on the other segment).
fn segments_meet(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2], eps: f64) -> bool {
    let orient = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
        (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    };
    let (d1, d2) = (orient(a, b, c), orient(a, b, d));
    let (d3, d4) = (orient(c, d, a), orient(c, d, b));
    let strict = |x: f64, y: f64| (x > eps && y < -eps) || (x < -eps && y > eps);
    if strict(d1, d2) && strict(d3, d4) {
        return true;
    }
    // An end of one segment on the other one.
    let on = |p: [f64; 2], q: [f64; 2], r: [f64; 2], o: f64| {
        o.abs() <= eps
            && r[0] >= p[0].min(q[0]) - 1e-12
            && r[0] <= p[0].max(q[0]) + 1e-12
            && r[1] >= p[1].min(q[1]) - 1e-12
            && r[1] <= p[1].max(q[1]) + 1e-12
    };
    on(a, b, c, d1) || on(a, b, d, d2) || on(c, d, a, d3) || on(c, d, b, d4)
}

// ---------------------------------------------------------------------------------------------
// Working state

/// How a fraction of the input section maps to the current chain: reverse, then rotate.
#[derive(Clone, Copy, Debug, Default)]
struct ToInput {
    reversed: bool,
    offset: f64,
    closed: bool,
}

impl ToInput {
    fn apply(&self, f: f64) -> f64 {
        let s = if self.reversed { 1.0 - f } else { f };
        if self.closed {
            (s - self.offset).rem_euclid(1.0)
        } else {
            s
        }
    }

    fn rotate(&mut self, d: f64) {
        if self.closed {
            self.offset = (self.offset + d).rem_euclid(1.0);
        }
    }

    fn reverse(&mut self) {
        self.reversed = !self.reversed;
        self.offset = (-self.offset).rem_euclid(1.0);
    }
}

#[derive(Clone, Debug)]
struct Work {
    chain: Chain,
    table: Table,
    geo: Geo,
    to_input: ToInput,
    /// Hard (mapped) vertex fractions: (mapping index, on the gap's first section?, fraction).
    hard: Vec<(usize, bool, f64)>,
    /// Own fraction → global fraction anchors (matching).
    phi: Vec<(f64, f64)>,
    link: f64,
}

impl Work {
    fn new(chain: Chain, link: f64) -> Work {
        let table = Table::of(&chain);
        let geo = Geo::of(&table, chain.closed, link);
        let to_input = ToInput {
            closed: chain.closed,
            ..ToInput::default()
        };
        Work {
            chain,
            table,
            geo,
            to_input,
            hard: Vec::new(),
            phi: Vec::new(),
            link,
        }
    }

    fn refresh(&mut self) {
        self.table = Table::of(&self.chain);
        self.geo = Geo::of(&self.table, self.chain.closed, self.link);
    }

    fn reverse(&mut self) {
        self.chain.reverse();
        self.to_input.reverse();
        let closed = self.chain.closed;
        for h in &mut self.hard {
            h.2 = if closed {
                (1.0 - h.2).rem_euclid(1.0)
            } else {
                1.0 - h.2
            };
        }
        self.refresh();
    }

    fn rotate_to(&mut self, frac: f64, tol: &Tolerance) {
        let used = self.chain.rotate_to(frac, tol);
        self.to_input.rotate(used);
        for h in &mut self.hard {
            let f = (h.2 - used).rem_euclid(1.0);
            h.2 = if f >= 1.0 - VERTEX_EPS { 0.0 } else { f };
        }
        self.refresh();
    }

    /// Splits at every global fraction (through `φ⁻¹`).
    /// The cuts are located through the (current) sample table and made in one pass per
    /// segment; a piece's length is its share of the fractions (exact sum).
    fn split_to(&mut self, global: &[f64]) -> Result<(), SectionProblem> {
        let fr = self.chain.fracs();
        let total = self.chain.total();
        let n = self.chain.segs.len();
        let mut cuts: Vec<Vec<(f64, f64)>> = vec![Vec::new(); n];
        for g in global {
            let f = inv_pl(&self.phi, *g);
            if (self.chain.closed && f >= 1.0 - VERTEX_EPS)
                || fr.iter().any(|v| (v - f).abs() <= VERTEX_EPS)
            {
                continue;
            }
            if let Some((k, t)) = self.table.param(f) {
                cuts[k].push((t, f));
            }
        }
        let mut segs = Vec::with_capacity(global.len());
        let mut lens = Vec::with_capacity(global.len());
        for (k, mut cs) in cuts.into_iter().enumerate() {
            let end = if k + 1 < fr.len() { fr[k + 1] } else { 1.0 };
            cs.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut rest = self.chain.segs[k].clone();
            let mut from = fr[k];
            for (t, f) in cs {
                if let Ok((l, r)) = rest.split(t) {
                    segs.push(l);
                    lens.push((f - from) * total);
                    rest = r;
                    from = f;
                }
            }
            segs.push(rest);
            lens.push((end - from) * total);
        }
        if segs.len() != n {
            self.chain.segs = segs;
            self.chain.lens = lens;
            self.chain.free_seam = false;
        }
        let want = if self.chain.closed {
            global.len()
        } else {
            global.len().saturating_sub(1)
        };
        if self.chain.segs.len() == want {
            Ok(())
        } else {
            Err(SectionProblem::ZeroLength)
        }
    }

    /// The point at arc-length fraction `f` (closed chains wrap).
    fn point(&self, f: f64) -> Point3 {
        let f = if self.chain.closed {
            f.rem_euclid(1.0)
        } else {
            f.clamp(0.0, 1.0)
        };
        self.table.at(f)
    }

    /// The matched vertices (segment starts; open chains also their end).
    fn vertices(&self) -> Vec<Point3> {
        let mut v: Vec<Point3> = self.chain.segs.iter().map(NurbsCurve3::start).collect();
        if !self.chain.closed
            && let Some(l) = self.chain.segs.last()
        {
            v.push(l.end());
        }
        v
    }
}

#[derive(Clone, Debug)]
enum Item {
    Point(Point3),
    Chain(Box<Work>),
}

impl Item {
    fn work(&self) -> Option<&Work> {
        match self {
            Item::Chain(w) => Some(w),
            Item::Point(_) => None,
        }
    }

    fn centre(&self) -> Point3 {
        match self {
            Item::Chain(w) => w.geo.centroid,
            Item::Point(p) => *p,
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Orientation and coincidence

fn orient(items: &mut [Item]) {
    let first = items.first().map_or(Point3::ZERO, Item::centre);
    let last = items.last().map_or(Point3::ZERO, Item::centre);
    let travel = last - first;
    // The previous oriented closed section: (normal, centroid).
    let mut prev_closed: Option<(Vec3, Point3)> = None;
    let mut prev_open: Option<(Point3, Point3)> = None;
    for it in items.iter_mut() {
        let Item::Chain(w) = it else {
            continue;
        };
        if w.chain.closed {
            if w.geo.ambiguous() {
                continue;
            }
            let nn = w.geo.area.normalize();
            let flip = match prev_closed {
                None => {
                    let t = travel.normalize_or_zero();
                    nn.dot(t) < -0.1
                }
                Some((pn, pc)) => {
                    let d = nn.dot(pn);
                    if d.abs() >= 0.1 {
                        d < 0.0
                    } else {
                        let t = (w.geo.centroid - pc).normalize_or_zero();
                        nn.dot(t) * pn.dot(t) < 0.0
                    }
                }
            };
            if flip {
                w.reverse();
            }
            prev_closed = Some((w.geo.area.normalize(), w.geo.centroid));
        } else {
            let (s, e) = (
                w.chain.segs[0].start(),
                w.chain.segs[w.chain.segs.len() - 1].end(),
            );
            if let Some((ps, pe)) = prev_open
                && s.distance(ps) + e.distance(pe) > e.distance(ps) + s.distance(pe)
            {
                w.reverse();
            }
            let (s, e) = (
                w.chain.segs[0].start(),
                w.chain.segs[w.chain.segs.len() - 1].end(),
            );
            prev_open = Some((s, e));
        }
    }
}

fn check_coincident(items: &[Item], closed: bool, link: f64) -> Result<(), LoftError> {
    let n = items.len();
    let gaps = if closed { n } else { n - 1 };
    for g in 0..gaps {
        let (a, b) = (&items[g], &items[(g + 1) % n]);
        let blamed = if g + 1 == n { 0 } else { g + 1 };
        let flat = match (a, b) {
            (Item::Chain(x), Item::Chain(y)) => match (x.geo.plane, y.geo.plane) {
                (Some(na), Some(nb)) => {
                    angle(na, nb).min(angle(na, -nb)) <= 1e-6
                        && (y.geo.centroid - x.geo.centroid).dot(na).abs() <= link
                }
                _ => false,
            },
            (Item::Chain(x), Item::Point(p)) | (Item::Point(p), Item::Chain(x)) => x
                .geo
                .plane
                .is_some_and(|nn| (*p - x.geo.centroid).dot(nn).abs() <= link),
            (Item::Point(p), Item::Point(q)) => p.distance(*q) <= link,
        };
        if flat {
            return Err(LoftError::Section {
                section: blamed,
                reason: SectionProblem::Coincident,
            });
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// Mapping

/// Mapping points converted to current fractions, made hard vertices; returns per gap the
/// mapping indices on it.
fn mapping_points(
    items: &mut [Item],
    o: &PrepareOpts,
    tol: &Tolerance,
) -> Result<Vec<Vec<usize>>, LoftError> {
    let n = items.len();
    let mut per_gap = vec![Vec::new(); n];
    for (mi, mp) in o.mapping.iter().enumerate() {
        let bad = || LoftError::Section {
            section: mp.section,
            reason: SectionProblem::MappingOutOfRange,
        };
        if mp.section + 1 >= n {
            return Err(bad());
        }
        for (idx, f, this) in [
            (mp.section, mp.s_this, true),
            (mp.section + 1, mp.s_next, false),
        ] {
            let Item::Chain(w) = &mut items[idx] else {
                return Err(bad());
            };
            // Closed sections: 1 is the start again.
            if !(0.0..=1.0).contains(&f) {
                return Err(bad());
            }
            let cur = w.to_input.apply(f);
            let cur = if w.chain.closed && cur >= 1.0 - VERTEX_EPS {
                0.0
            } else {
                cur
            };
            w.hard.push((mi, this, cur));
        }
        per_gap[mp.section].push(mi);
    }
    // Make them vertices. A free seam first moves onto a hard point so that the seam is no extra
    // vertex.
    for it in items.iter_mut() {
        let Item::Chain(w) = it else { continue };
        if w.hard.is_empty() {
            continue;
        }
        if w.chain.free_seam {
            let f = w.hard[0].2;
            w.rotate_to(f, tol);
            w.chain.free_seam = false;
        }
        let fr: Vec<f64> = w.hard.iter().map(|h| h.2).collect();
        for f in fr {
            w.chain.split_at(f);
        }
        w.refresh();
    }
    Ok(per_gap)
}

/// The mapping pairs of gap `g` as (fraction on `moving`, fraction on `fixed`), where `moving`
/// is section `g + 1` when `forward`, else section `g`.
fn gap_pairs(items: &[Item], pairs: &[Vec<usize>], g: usize, forward: bool) -> Vec<(f64, f64)> {
    let (Some(a), Some(b)) = (items[g].work(), items[g + 1].work()) else {
        return Vec::new();
    };
    let find = |w: &Work, mi: usize, this: bool| {
        w.hard
            .iter()
            .find(|h| h.0 == mi && h.1 == this)
            .map(|h| h.2)
    };
    pairs[g]
        .iter()
        .filter_map(|&mi| {
            let fa = find(a, mi, true)?;
            let fb = find(b, mi, false)?;
            Some(if forward { (fb, fa) } else { (fa, fb) })
        })
        .collect()
}

/// The fraction on the moving section corresponding to the fixed section's start, from
/// cyclic `(moving, fixed)` pairs.
fn moving_start(pairs: &[(f64, f64)]) -> Result<f64, ()> {
    let mut p = pairs.to_vec();
    p.sort_by(|a, b| a.1.total_cmp(&b.1));
    check_cyclic(&p)?;
    if let Some(z) = p.iter().find(|q| q.1.abs() <= VERTEX_EPS) {
        return Ok(z.0);
    }
    let (m_first, f_first) = p[0];
    let (m_last, f_last) = p[p.len() - 1];
    let df = f_first + 1.0 - f_last;
    let dm = if p.len() == 1 {
        1.0
    } else {
        (m_first - m_last).rem_euclid(1.0)
    };
    let t = (1.0 - f_last) / df;
    Ok((m_last + t * dm).rem_euclid(1.0))
}

/// Pairs sorted by `fixed` must also be cyclically increasing in `moving` (no crossings).
fn check_cyclic(p: &[(f64, f64)]) -> Result<(), ()> {
    if p.len() < 2 {
        return Ok(());
    }
    let mut descents = 0;
    for i in 0..p.len() {
        let (a, b) = (p[i].0, p[(i + 1) % p.len()].0);
        if (a - b).abs() <= VERTEX_EPS || (p[i].1 - p[(i + 1) % p.len()].1).abs() <= VERTEX_EPS {
            return Err(());
        }
        if b < a {
            descents += 1;
        }
    }
    if descents == 1 { Ok(()) } else { Err(()) }
}

// ---------------------------------------------------------------------------------------------
// Alignment

/// The twist cost frame of a gap.
struct Frame {
    axis: Vec3,
}

impl Frame {
    fn of(a: &Work, b: &Work) -> Frame {
        let na = a
            .geo
            .plane
            .filter(|_| a.geo.closed)
            .map(|_| a.geo.area.normalize_or_zero());
        let nb = b
            .geo
            .plane
            .filter(|_| b.geo.closed)
            .map(|_| b.geo.area.normalize_or_zero());
        let sum = na.unwrap_or(Vec3::ZERO) + nb.unwrap_or(Vec3::ZERO);
        let travel = b.geo.centroid - a.geo.centroid;
        let axis = if sum.length() > 0.5 {
            sum.normalize()
        } else if travel.length() > 1e-12 * a.geo.extent.max(b.geo.extent) {
            travel.normalize()
        } else {
            a.geo.area.normalize_or(Vec3::Z)
        };
        Frame { axis }
    }

    fn radial(&self, p: Point3, c: Point3) -> Vec3 {
        let d = p - c;
        d - self.axis * self.axis.dot(d)
    }
}

/// The fixed section's samples of a twist cost: point and centroid offset at fraction `j/64`.
fn fixed_samples(fixed: &Work) -> Vec<Point3> {
    (0..ALIGN_SAMPLES)
        .map(|j| fixed.point(j as f64 / ALIGN_SAMPLES as f64))
        .collect()
}

/// Twist cost of starting `moving` at `c` (reversed: running backwards) against `fixed`: over 64
/// corresponding points, `1 − cos` of the angle between their radial directions about the gap
/// axis plus their squared distance relative to the section size (both measured from the
/// centroids). Smooth, so a free seam has a unique best position (a sum of plain angles is
/// minimised by a median, which need not be unique).
fn cost(
    fixed: &Work,
    fp: &[Point3],
    moving: &Work,
    mp: &dyn Fn(f64) -> Point3,
    fr: &Frame,
    c: f64,
    reversed: bool,
) -> f64 {
    let rho = fixed.geo.extent.max(moving.geo.extent).max(1e-300);
    let mut sum = 0.0;
    for (j, p) in fp.iter().enumerate() {
        let s = j as f64 / ALIGN_SAMPLES as f64;
        let p = *p;
        let q = if reversed { mp(c - s) } else { mp(c + s) };
        let (rp, rq) = (
            fr.radial(p, fixed.geo.centroid),
            fr.radial(q, moving.geo.centroid),
        );
        let lens = rp.length() * rq.length();
        if lens > 0.0 {
            // 1 − cos of the angle between them.
            sum += 1.0 - rp.dot(rq) / lens;
        }
        let d = ((p - fixed.geo.centroid) - (q - moving.geo.centroid)).length() / rho;
        sum += d * d;
    }
    sum
}

/// Samples per free seam for [`Dense`].
const DENSE: usize = 2 * ALIGN_SAMPLES;

/// Exact points of a closed chain at `k / DENSE`, interpolated by Catmull–Rom splines (error
/// of the order of the sample spacing to the fourth power): the free-seam search evaluates
/// thousands of points.
struct Dense(Vec<Point3>);

impl Dense {
    fn of(w: &Work) -> Dense {
        Dense(
            (0..DENSE)
                .map(|k| w.point(k as f64 / DENSE as f64))
                .collect(),
        )
    }

    fn at(&self, f: f64) -> Point3 {
        let n = self.0.len();
        let x = f.rem_euclid(1.0) * n as f64;
        let i = (x.floor() as usize).min(n - 1);
        let t = x - i as f64;
        let p = |k: usize| self.0[(i + n + k - 1) % n];
        let (p0, p1, p2, p3) = (p(0), p(1), p(2), p(3));
        let t2 = t * t;
        let t3 = t2 * t;
        (p1 * 2.0
            + (p2 - p0) * t
            + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2
            + (p1 * 3.0 - p0 - p2 * 3.0 + p3) * t3)
            * 0.5
    }
}

/// The twist-minimising start of `moving` against `fixed`: (fraction, reversed).
fn best_start(fixed: &Work, moving: &Work) -> (f64, bool) {
    let fr = Frame::of(fixed, moving);
    let fp = fixed_samples(fixed);
    let dense = moving.chain.free_seam.then(|| Dense::of(moving));
    let exact = |f: f64| moving.point(f);
    let interp = |f: f64| dense.as_ref().map_or(Point3::ZERO, |d| d.at(f));
    let mp: &dyn Fn(f64) -> Point3 = if dense.is_some() { &interp } else { &exact };
    let dirs: &[bool] = if moving.geo.ambiguous() {
        &[false, true]
    } else {
        &[false]
    };
    let mut best = (0.0, false, f64::INFINITY);
    let consider = |c: f64, r: bool, best: &mut (f64, bool, f64)| {
        let v = cost(fixed, &fp, moving, mp, &fr, c, r);
        if !best.2.is_finite() || v < best.2 - 1e-9 * best.2.abs().max(1e-12) {
            *best = (c, r, v);
        }
    };
    for &r in dirs {
        if moving.chain.free_seam {
            for i in 0..ALIGN_SAMPLES {
                consider(i as f64 / ALIGN_SAMPLES as f64, r, &mut best);
            }
        } else {
            for f in moving.chain.fracs() {
                consider(f, r, &mut best);
            }
        }
    }
    if moving.chain.free_seam {
        // Golden-section refinement around the best grid point.
        let h = 1.0 / ALIGN_SAMPLES as f64;
        let (mut lo, mut hi) = (best.0 - h, best.0 + h);
        let r = best.1;
        let g = 0.5 * (5f64.sqrt() - 1.0);
        let f = |c: f64| cost(fixed, &fp, moving, mp, &fr, c, r);
        let (mut x1, mut x2) = (hi - g * (hi - lo), lo + g * (hi - lo));
        let (mut f1, mut f2) = (f(x1), f(x2));
        for _ in 0..30 {
            if f1 <= f2 {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = hi - g * (hi - lo);
                f1 = f(x1);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + g * (hi - lo);
                f2 = f(x2);
            }
        }
        let mut x = 0.5 * (lo + hi);
        // Polish on the exact points: parabola steps (the cost is smooth near its minimum),
        // so the seam does not depend on where the interpolation samples fell.
        let fe = |c: f64| cost(fixed, &fp, moving, &exact, &fr, c, r);
        let d = 1e-5;
        let (a, b, c) = (fe(x - d), fe(x), fe(x + d));
        let den = a - 2.0 * b + c;
        if den > 0.0 {
            let step = 0.5 * d * (a - c) / den;
            if step.abs() <= d {
                x += step;
            }
        }
        best.0 = x.rem_euclid(1.0);
    }
    (best.0, best.1)
}

fn align(items: &mut [Item], pairs: &[Vec<usize>], tol: &Tolerance) -> Result<(), LoftError> {
    let n = items.len();
    let closed_chain = |it: &Item| it.work().is_some_and(|w| w.chain.closed);
    if !items.iter().any(closed_chain) {
        return Ok(());
    }
    // Alignment starts at the first section with corners.
    let anchor = (0..n)
        .find(|&i| items[i].work().is_some_and(|w| !w.chain.free_seam))
        .or_else(|| (0..n).find(|&i| items[i].work().is_some()))
        .unwrap_or(0);
    let order: Vec<(usize, usize, bool)> = (anchor + 1..n)
        .map(|s| (s, s - 1, true))
        .chain((0..anchor).rev().map(|s| (s, s + 1, false)))
        .collect();
    for (s, fixed, forward) in order {
        if items[s].work().is_none() || items[fixed].work().is_none() {
            continue;
        }
        let g = s.min(fixed);
        let mp = gap_pairs(items, pairs, g, forward);
        let conflict = || LoftError::Section {
            section: g,
            reason: SectionProblem::MappingConflict,
        };
        let (start, reversed) = if mp.is_empty() {
            let (Some(f), Some(m)) = (items[fixed].work(), items[s].work()) else {
                continue;
            };
            best_start(f, m)
        } else {
            (moving_start(&mp).map_err(|()| conflict())?, false)
        };
        let Item::Chain(w) = &mut items[s] else {
            continue;
        };
        if reversed {
            w.reverse();
        }
        let start = if reversed {
            (1.0 - start).rem_euclid(1.0)
        } else {
            start
        };
        if start.abs() > VERTEX_EPS && (1.0 - start).abs() > VERTEX_EPS {
            w.rotate_to(start, tol);
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// Matching

/// Piecewise-linear interpolation through sorted `(x, y)` anchors (exact at an anchor).
fn pl(anchors: &[(f64, f64)], x: f64) -> f64 {
    if let Some(a) = anchors.iter().find(|a| a.0.to_bits() == x.to_bits()) {
        return a.1;
    }
    if anchors.len() < 2 {
        return x;
    }
    let i = anchors
        .partition_point(|a| a.0 < x)
        .clamp(1, anchors.len() - 1);
    let (x0, y0) = anchors[i - 1];
    let (x1, y1) = anchors[i];
    if x1 > x0 {
        y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    } else {
        y0
    }
}

/// The inverse of [`pl`] (anchors increasing in both).
fn inv_pl(anchors: &[(f64, f64)], y: f64) -> f64 {
    let swapped: Vec<(f64, f64)> = anchors.iter().map(|a| (a.1, a.0)).collect();
    pl(&swapped, y)
}

/// Matches every chain's vertices into one global vertex list; sets each chain's `φ`.
fn match_vertices(items: &mut [Item], pairs: &[Vec<usize>]) -> Result<Vec<f64>, LoftError> {
    let n = items.len();
    let mut global: Vec<f64> = Vec::new();
    let mut prev: Option<usize> = None;
    for s in 0..n {
        let Some(w) = items[s].work() else {
            continue;
        };
        let closed = w.chain.closed;
        let own = w.chain.fracs();
        // ψ: own → previous section's own fractions, through the gap's mapping.
        let beta_anchors: Vec<(f64, f64)> = match prev {
            Some(p) if p + 1 == s => {
                let mut mp = gap_pairs(items, pairs, p, true);
                mp.push((0.0, 0.0));
                mp.push((1.0, 1.0));
                mp.sort_by(|a, b| a.0.total_cmp(&b.0));
                mp.dedup_by(|a, b| (a.0 - b.0).abs() <= VERTEX_EPS);
                if mp.windows(2).any(|w| w[1].1 <= w[0].1) {
                    return Err(LoftError::Section {
                        section: p,
                        reason: SectionProblem::MappingConflict,
                    });
                }
                let phi_p = items[p].work().map(|w| w.phi.clone()).unwrap_or_default();
                mp.into_iter().map(|(x, y)| (x, pl(&phi_p, y))).collect()
            }
            _ => vec![(0.0, 0.0), (1.0, 1.0)],
        };
        let beta: Vec<f64> = own.iter().map(|v| pl(&beta_anchors, *v)).collect();
        let hard: Vec<bool> = own
            .iter()
            .enumerate()
            .map(|(i, v)| {
                i == 0
                    || (!closed && i + 1 == own.len())
                    || w.hard.iter().any(|h| (h.2 - v).abs() <= VERTEX_EPS)
            })
            .collect();
        let matched = dp_match(&beta, &hard, &global);
        // Global positions of the own vertices: matched ones snap, others are placed
        // proportionally between the matched ones.
        let mut anchors: Vec<(f64, f64)> = vec![(0.0, 0.0)];
        for (i, m) in matched.iter().enumerate() {
            if let Some(j) = m {
                anchors.push((beta[i], global[*j]));
            }
        }
        anchors.push((1.0, 1.0));
        anchors.sort_by(|a, b| a.0.total_cmp(&b.0));
        anchors.dedup_by(|a, b| a.0.to_bits() == b.0.to_bits());
        let mut phi: Vec<(f64, f64)> = Vec::with_capacity(own.len() + 1);
        let mut new = Vec::new();
        for (i, v) in own.iter().enumerate() {
            let g = match matched[i] {
                Some(j) => global[j],
                None => {
                    let g = pl(&anchors, beta[i]);
                    new.push(g);
                    g
                }
            };
            phi.push((*v, g));
        }
        if closed {
            phi.push((1.0, 1.0));
        }
        global.extend(new);
        global.sort_by(f64::total_cmp);
        global.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);
        if let Item::Chain(w) = &mut items[s] {
            w.phi = phi;
        }
        prev = Some(s);
    }
    Ok(global)
}

/// Order-preserving matching of `beta` (sorted) to `global` (sorted): most matches (hard
/// vertices first), then least total distance; a vertex matches an entry within
/// [`SNAP_FRACTION`] (a hard one only an entry at its exact position).
fn dp_match(beta: &[f64], hard: &[bool], global: &[f64]) -> Vec<Option<usize>> {
    let (m, k) = (beta.len(), global.len());
    if k == 0 {
        return vec![None; m];
    }
    let gain = |i: usize, j: usize| -> Option<f64> {
        let d = (beta[i] - global[j]).abs();
        if hard[i] {
            (d <= VERTEX_EPS).then_some(1e6)
        } else {
            (d <= SNAP_FRACTION).then_some(1.0 - d)
        }
    };
    // score[i][j]: best for the first i vertices and first j entries.
    let w = k + 1;
    let mut score = vec![0.0f64; (m + 1) * w];
    let mut step = vec![0u8; (m + 1) * w]; // 0 skip vertex, 1 skip entry, 2 match
    for i in 0..=m {
        for j in 0..=k {
            if i == 0 && j == 0 {
                continue;
            }
            let mut best = f64::NEG_INFINITY;
            let mut how = 0;
            if i > 0 {
                best = score[(i - 1) * w + j];
                how = 0;
            }
            if j > 0 && score[i * w + j - 1] > best {
                best = score[i * w + j - 1];
                how = 1;
            }
            if i > 0
                && j > 0
                && let Some(gv) = gain(i - 1, j - 1)
                && score[(i - 1) * w + j - 1] + gv > best
            {
                best = score[(i - 1) * w + j - 1] + gv;
                how = 2;
            }
            score[i * w + j] = best;
            step[i * w + j] = how;
        }
    }
    let mut out = vec![None; m];
    let (mut i, mut j) = (m, k);
    while i > 0 || j > 0 {
        match step[i * w + j] {
            2 => {
                out[i - 1] = Some(j - 1);
                i -= 1;
                j -= 1;
            }
            1 => j -= 1,
            _ => i -= 1,
        }
    }
    out
}

// ---------------------------------------------------------------------------------------------
// Diagnostics

fn diagnose(items: &[Item], closed: bool) -> LoftDiagnostics {
    let n = items.len();
    let gaps = if closed { n } else { n - 1 };
    let mut d = LoftDiagnostics::default();
    for g in 0..gaps {
        let (a, b) = (&items[g], &items[(g + 1) % n]);
        let (lines, twist) = match (a, b) {
            (Item::Chain(x), Item::Chain(y)) => {
                let lines: Vec<(Point3, Point3)> =
                    x.vertices().into_iter().zip(y.vertices()).collect();
                let fr = Frame::of(x, y);
                let (mut ss, mut cs, mut used) = (0.0, 0.0, 0);
                for j in 0..ALIGN_SAMPLES {
                    let gf = if x.chain.closed {
                        j as f64 / ALIGN_SAMPLES as f64
                    } else {
                        j as f64 / (ALIGN_SAMPLES - 1) as f64
                    };
                    let p = x.point(inv_pl(&x.phi, gf));
                    let q = y.point(inv_pl(&y.phi, gf));
                    let (rp, rq) = (fr.radial(p, x.geo.centroid), fr.radial(q, y.geo.centroid));
                    if rp.length() > 0.0 && rq.length() > 0.0 {
                        let sgn = fr.axis.dot(rp.cross(rq));
                        let a = rp.cross(rq).length().atan2(rp.dot(rq));
                        let a = if sgn < 0.0 { -a } else { a };
                        ss += a.sin();
                        cs += a.cos();
                        used += 1;
                    }
                }
                let twist = if used == 0 {
                    0.0
                } else {
                    ss.atan2(cs).to_degrees()
                };
                if crossing(&lines, fr.axis) {
                    d.warnings
                        .push(LoftWarning::CrossingCorrespondence { gap: g });
                }
                (lines, twist)
            }
            (Item::Chain(x), Item::Point(p)) => {
                (x.vertices().into_iter().map(|v| (v, *p)).collect(), 0.0)
            }
            (Item::Point(p), Item::Chain(y)) => {
                (y.vertices().into_iter().map(|v| (*p, v)).collect(), 0.0)
            }
            (Item::Point(p), Item::Point(q)) => (vec![(*p, *q)], 0.0),
        };
        if twist.abs() > HIGH_TWIST_DEG {
            d.warnings
                .push(LoftWarning::HighTwist { gap: g, deg: twist });
        }
        d.correspondence.push(lines);
        d.twist_deg.push(twist);
    }
    d
}

/// Whether two correspondence lines cross in the projection along `axis`.
fn crossing(lines: &[(Point3, Point3)], axis: Vec3) -> bool {
    let u = axis.any_orthonormal_vector();
    let v = axis.cross(u);
    let p2 = |p: Point3| [p.dot(u), p.dot(v)];
    let seg: Vec<([f64; 2], [f64; 2])> = lines.iter().map(|l| (p2(l.0), p2(l.1))).collect();
    let scale = lines
        .iter()
        .map(|l| l.0.distance(l.1))
        .fold(0.0, f64::max)
        .max(1e-300);
    let eps = 1e-9 * scale * scale;
    let orient = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    };
    let strict = |x: f64, y: f64| (x > eps && y < -eps) || (x < -eps && y > eps);
    for i in 0..seg.len() {
        for j in i + 1..seg.len() {
            let ((a, b), (c, e)) = (seg[i], seg[j]);
            if strict(orient(a, b, c), orient(a, b, e)) && strict(orient(c, e, a), orient(c, e, b))
            {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pl_and_inverse_round_trip() {
        let a = [(0.0, 0.0), (0.3, 0.25), (1.0, 1.0)];
        for x in [0.0, 0.1, 0.3, 0.5, 1.0] {
            let y = pl(&a, x);
            assert!((inv_pl(&a, y) - x).abs() < 1e-15);
        }
    }

    #[test]
    fn moving_start_of_one_pair_is_a_shift() {
        let s = moving_start(&[(0.7, 0.2)]).unwrap();
        assert!((s - 0.5).abs() < 1e-15);
        assert!(moving_start(&[(0.1, 0.2), (0.6, 0.7)]).is_ok());
        // Crossing pairs.
        assert!(moving_start(&[(0.1, 0.2), (0.6, 0.7), (0.3, 0.9)]).is_err());
    }

    #[test]
    fn dp_keeps_order_and_snaps() {
        let global = [0.0, 0.25, 0.5, 0.75];
        let beta = [0.0, 0.26, 0.5, 0.6, 0.76];
        let hard = [true, false, false, false, false];
        let m = dp_match(&beta, &hard, &global);
        assert_eq!(m, vec![Some(0), Some(1), Some(2), None, Some(3)]);
    }
}
