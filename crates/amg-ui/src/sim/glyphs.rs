//! Constraint and load glyphs (RND-07 overlays) on the target faces of the active load case.
//!
//! [`compute`] is pure: it resolves the load case on the analysis surface (FEM-13
//! `resolve_load_case`, `target_triangles`) and places each item's marks on its target:
//! - **anchors**: up to [`MAX_ANCHORS`] points on the target, spread by farthest-point
//!   sampling over points spaced about one glyph apart on its triangles (deterministic), each
//!   with the outward normal;
//! - **arrows** for loads: force (normal or a direction), pressure (into the face), bearing
//!   (on the loaded half of the cylinder), gravity (one arrow at the model centre); an arrow
//!   that pushes into the face ends on it, one that pulls starts on it;
//! - **circles** for pins and bearings: rings around the cylinder axis at three stations
//!   along the face.
//!
//! [`draw`] turns a [`GlyphSet`] into world-space polylines: hatching (fixed), rings (pin),
//! rollers (frictionless), normal ticks (symmetry) and arrows. The glyph size is a fraction of
//! the model's bounding-box diagonal, so glyphs keep their size relative to the part and the
//! placement does not depend on the camera (the layer computes it in a job). Everything is
//! x-ray drawn: parts behind the model are dimmed, not hidden.

use amg_core::{Point3, Vec3};
use amg_doc::{Design, Evaluated};
use amg_features::sim::{Study, StudyGeometry, resolve_load_case, target_triangles};
use amg_fem::FemDiagnostic;
use amg_fem::mesh::PatchInfo;
use amg_fem::model::{Constraint, Direction, Load, Target};
use amg_render::{DepthMode, LineStyle, OverlayList};

use super::ItemRef;
use super::bc::BcKind;

/// The glyph kind is the constraint or load kind.
pub type GlyphKind = BcKind;

/// At most this many anchors per item.
pub const MAX_ANCHORS: usize = 12;
/// At most this many triangles (spread over the target) give sampling candidates per item.
const MAX_CANDIDATES: usize = 4096;
/// A triangle edge is split into at most this many parts for candidates.
const MAX_SPLIT: f64 = 12.0;
/// Relative slack of distance comparisons in anchor sampling (see [`anchors`]).
const TIE: f64 = 1e-9;
/// Absolute slack, mm².
const TIE_ABS: f64 = 1e-12;
/// Glyph size as a fraction of the model's bounding-box diagonal.
pub const SIZE_FRACTION: f64 = 0.06;
/// Segments of a drawn circle.
const CIRCLE_SEGMENTS: usize = 40;

/// Constraint colour (linear RGBA): blue.
pub const CONSTRAINT_COLOR: [f32; 4] = [0.05, 0.42, 0.95, 1.0];
/// Load colour (linear RGBA): orange.
pub const LOAD_COLOR: [f32; 4] = [0.95, 0.32, 0.04, 1.0];
/// Gravity colour (linear RGBA): purple.
pub const GRAVITY_COLOR: [f32; 4] = [0.55, 0.22, 0.85, 1.0];

/// One constraint's or load's glyph.
#[derive(Clone, Debug, PartialEq)]
pub struct SimGlyph {
    /// The item in its load case.
    pub item: ItemRef,
    /// Its kind.
    pub kind: GlyphKind,
    /// Its name.
    pub name: String,
    /// Points on the target with the outward surface normal there (zero for edges and
    /// vertices).
    pub anchors: Vec<(Point3, Vec3)>,
    /// Loads: where an arrow touches the target and the unit load direction.
    pub arrows: Vec<(Point3, Vec3)>,
    /// Pins and bearings: circles (centre, unit axis, radius) on the cylinder.
    pub circles: Vec<(Point3, Vec3, f64)>,
}

/// The glyphs of one load case.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GlyphSet {
    /// One glyph per active (not suppressed) item whose target resolved, in item order
    /// (constraints, then loads).
    pub glyphs: Vec<SimGlyph>,
    /// Glyph length, mm.
    pub size: f64,
    /// Findings of the target resolution (unresolved references).
    pub diagnostics: Vec<FemDiagnostic>,
}

/// The glyphs of load case `case` of `s` on the analysis surface `g`.
pub fn compute(s: &Study, case: usize, g: &StudyGeometry, d: &Design, e: &Evaluated) -> GlyphSet {
    let mut out = GlyphSet {
        size: glyph_size(g),
        ..GlyphSet::default()
    };
    let Some(def) = s.cases.get(case) else {
        return out;
    };
    let (resolved, diags) = resolve_load_case(def, g, d, e);
    out.diagnostics = diags;
    let size = out.size;
    let active_c = def
        .constraints
        .iter()
        .enumerate()
        .filter(|(_, c)| !c.suppressed);
    for ((i, c), r) in active_c.zip(&resolved.constraints) {
        let Some(kind) = BcKind::of_constraint(&c.item) else {
            continue;
        };
        if let Some(glyph) = constraint_glyph(g, ItemRef::Constraint(i), kind, &c.name, r, size) {
            out.glyphs.push(glyph);
        }
    }
    let active_l = def.loads.iter().enumerate().filter(|(_, l)| !l.suppressed);
    for ((i, l), r) in active_l.zip(&resolved.loads) {
        let Some(kind) = BcKind::of_load(&l.item) else {
            continue;
        };
        if let Some(glyph) = load_glyph(g, ItemRef::Load(i), kind, &l.name, r, size) {
            out.glyphs.push(glyph);
        }
    }
    out
}

/// Bounding box of the analysis surface (`None` when empty).
fn model_bounds(g: &StudyGeometry) -> Option<(Point3, Point3)> {
    let mut lo = Point3::splat(f64::INFINITY);
    let mut hi = Point3::splat(f64::NEG_INFINITY);
    for b in &g.input.bodies {
        for p in &b.positions {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
    }
    (lo.x <= hi.x).then_some((lo, hi))
}

/// The glyph size: [`SIZE_FRACTION`] of the model diagonal, rounded down to 1, 2 or 5 × 10ⁿ
/// mm, so it does not change (and the glyphs do not jump) with every small edit.
fn glyph_size(g: &StudyGeometry) -> f64 {
    model_bounds(g).map_or(1.0, |(lo, hi)| {
        nice_floor((hi - lo).length() * SIZE_FRACTION)
    })
}

/// The largest 1, 2 or 5 × 10ⁿ not above `v` (`1e-3` for tiny or invalid values).
pub fn nice_floor(v: f64) -> f64 {
    if !(v.is_finite() && v > 1e-3) {
        return 1e-3;
    }
    let p = 10f64.powf(v.log10().floor());
    let m = v / p;
    let step = if m >= 5.0 {
        5.0
    } else if m >= 2.0 {
        2.0
    } else {
        1.0
    };
    step * p
}

/// Up to [`MAX_ANCHORS`] points of `tris` (see the module docs) with their normals; points of
/// degenerate triangles (edges, vertices) have a zero normal.
fn anchors(tris: &[[Point3; 3]], size: f64) -> Vec<(Point3, Vec3)> {
    if tris.is_empty() {
        return Vec::new();
    }
    // Candidates: points spread over each triangle (or along each edge segment) at about the
    // anchor spacing, so a face of two large triangles still gets several marks.
    let spacing = (size * 0.9).max(1e-9);
    let per = |len: f64| -> usize {
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "clamped"
        )]
        let k = (len / spacing).ceil().clamp(1.0, MAX_SPLIT) as usize;
        k
    };
    let stride = tris.len().div_ceil(MAX_CANDIDATES).max(1);
    let mut cands: Vec<(Point3, Vec3, f64)> = Vec::new();
    for t in tris.iter().step_by(stride) {
        let n = (t[1] - t[0]).cross(t[2] - t[0]);
        let area = 0.5 * n.length();
        if area > 0.0 {
            let normal = n / (2.0 * area);
            let longest = [(t[1] - t[0]), (t[2] - t[1]), (t[0] - t[2])]
                .iter()
                .map(|e| e.length())
                .fold(0.0, f64::max);
            let k = per(longest);
            let w = area / (k * k) as f64;
            let (u, v) = ((t[1] - t[0]) / k as f64, (t[2] - t[0]) / k as f64);
            // The centroids of the k² sub-triangles.
            for i in 0..k {
                for j in 0..k - i {
                    let (fi, fj) = (i as f64, j as f64);
                    cands.push((
                        t[0] + u * (fi + 1.0 / 3.0) + v * (fj + 1.0 / 3.0),
                        normal,
                        w,
                    ));
                    if i + j + 1 < k {
                        cands.push((
                            t[0] + u * (fi + 2.0 / 3.0) + v * (fj + 2.0 / 3.0),
                            normal,
                            w,
                        ));
                    }
                }
            }
        } else {
            // An edge segment [p, q, q] or a vertex [p, p, p].
            let d = t[1] - t[0];
            let k = per(d.length());
            for i in 0..k {
                cands.push((t[0] + d * ((i as f64 + 0.5) / k as f64), Vec3::ZERO, 0.0));
            }
        }
        if cands.len() >= MAX_CANDIDATES * 4 {
            break;
        }
    }
    // Start at the candidate nearest the (area-weighted) centre.
    let total: f64 = cands.iter().map(|c| c.2).sum();
    let centre = if total > 0.0 {
        cands.iter().fold(Vec3::ZERO, |a, c| a + c.0 * c.2) / total
    } else {
        cands.iter().fold(Vec3::ZERO, |a, c| a + c.0) / cands.len() as f64
    };
    // Ties (common on regular tessellations) go to the first candidate; the relative slack
    // keeps rounding from breaking them differently when the part moves.
    let mut first = 0;
    let mut best = f64::INFINITY;
    for (i, c) in cands.iter().enumerate() {
        let d = (c.0 - centre).length_squared();
        if d < best * (1.0 - TIE) - TIE_ABS {
            best = d;
            first = i;
        }
    }
    let mut chosen = vec![first];
    let mut dist: Vec<f64> = cands
        .iter()
        .map(|c| (c.0 - cands[first].0).length_squared())
        .collect();
    let min_gap = (size * 0.6).powi(2);
    while chosen.len() < MAX_ANCHORS {
        let mut far = None;
        let mut far_d = min_gap;
        for (i, d) in dist.iter().enumerate() {
            if *d > far_d * (1.0 + TIE) + TIE_ABS {
                far_d = *d;
                far = Some(i);
            }
        }
        let Some(f) = far else { break };
        chosen.push(f);
        for (i, c) in cands.iter().enumerate() {
            dist[i] = dist[i].min((c.0 - cands[f].0).length_squared());
        }
    }
    chosen
        .into_iter()
        .map(|i| (cands[i].0, cands[i].1))
        .collect()
}

/// Rings around a cylinder target's axis at three stations along the face.
fn cylinder_circles(
    g: &StudyGeometry,
    t: &Target,
    tris: &[[Point3; 3]],
) -> Vec<(Point3, Vec3, f64)> {
    let Some(PatchInfo::Cylinder {
        origin,
        axis,
        radius,
    }) = g.target_patch_info(t)
    else {
        return Vec::new();
    };
    let axis = axis.normalize_or_zero();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for tri in tris {
        for p in tri {
            let s = (*p - origin).dot(axis);
            lo = lo.min(s);
            hi = hi.max(s);
        }
    }
    if lo > hi {
        return Vec::new();
    }
    [0.15, 0.5, 0.85]
        .into_iter()
        .map(|f| (origin + axis * (lo + (hi - lo) * f), axis, radius))
        .collect()
}

fn constraint_glyph(
    g: &StudyGeometry,
    item: ItemRef,
    kind: BcKind,
    name: &str,
    c: &Constraint,
    size: f64,
) -> Option<SimGlyph> {
    let t = c.target();
    if t.is_empty() {
        return None;
    }
    let tris = target_triangles(g, t);
    let anchors = anchors(&tris, size);
    let circles = if kind == BcKind::Pin {
        cylinder_circles(g, t, &tris)
    } else {
        Vec::new()
    };
    Some(SimGlyph {
        item,
        kind,
        name: name.to_owned(),
        anchors,
        arrows: Vec::new(),
        circles,
    })
}

fn load_glyph(
    g: &StudyGeometry,
    item: ItemRef,
    kind: BcKind,
    name: &str,
    l: &Load,
    size: f64,
) -> Option<SimGlyph> {
    let mut glyph = SimGlyph {
        item,
        kind,
        name: name.to_owned(),
        anchors: Vec::new(),
        arrows: Vec::new(),
        circles: Vec::new(),
    };
    if let Load::Gravity { accel } = l {
        let (lo, hi) = model_bounds(g)?;
        let d = accel.normalize_or_zero();
        if d == Vec3::ZERO {
            return None;
        }
        glyph.arrows.push(((lo + hi) * 0.5, d));
        return Some(glyph);
    }
    let t = l.target()?;
    if t.is_empty() {
        return None;
    }
    let tris = target_triangles(g, t);
    glyph.anchors = anchors(&tris, size);
    match l {
        Load::Force { total, dir, .. } => {
            let s = total.signum();
            for (p, n) in &glyph.anchors {
                let d = match dir {
                    Direction::Normal => *n * s,
                    Direction::Vector(v) => v.normalize_or_zero() * s,
                };
                if d != Vec3::ZERO {
                    glyph.arrows.push((*p, d));
                }
            }
        }
        Load::Pressure { p, .. } => {
            for (at, n) in &glyph.anchors {
                if *n != Vec3::ZERO {
                    glyph.arrows.push((*at, -*n * p.signum()));
                }
            }
        }
        Load::Bearing { total, dir, .. } => {
            let d = dir.normalize_or_zero() * total.signum();
            glyph.circles = cylinder_circles(g, t, &tris);
            let axis = glyph.circles.first().map(|c| (c.0, c.1));
            for (p, _) in &glyph.anchors {
                // Only the half the shaft pushes on.
                let loaded = axis.is_none_or(|(o, a)| {
                    let r = (*p - o) - a * (*p - o).dot(a);
                    r.dot(d) > 0.0
                });
                if loaded && d != Vec3::ZERO {
                    glyph.arrows.push((*p, d));
                }
            }
            // One ring is enough to show the bearing.
            glyph.circles.truncate(1);
        }
        _ => return None,
    }
    Some(glyph)
}

/// Two unit vectors spanning the plane normal to `n` (any pair for a zero `n`).
fn frame(n: Vec3) -> (Vec3, Vec3) {
    let n = if n == Vec3::ZERO { Vec3::Z } else { n };
    let a = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let t1 = n.cross(a).normalize();
    (t1, n.cross(t1).normalize())
}

fn style(color: [f32; 4]) -> LineStyle {
    LineStyle {
        width_px: 2.0,
        color,
        dash: None,
        depth: DepthMode::XRay { hidden_alpha: 0.3 },
    }
}

fn circle(out: &mut OverlayList, c: Point3, axis: Vec3, r: f64, st: LineStyle) {
    let (u, v) = frame(axis);
    let pts: Vec<Point3> = (0..=CIRCLE_SEGMENTS)
        .map(|i| {
            let a = std::f64::consts::TAU * i as f64 / CIRCLE_SEGMENTS as f64;
            c + (u * a.cos() + v * a.sin()) * r
        })
        .collect();
    out.polyline(&pts, st, None);
}

/// An arrow of length `len` touching `at`: ending on it when `d` points into the surface
/// (`n`), starting on it otherwise.
fn arrow(out: &mut OverlayList, at: Point3, d: Vec3, n: Vec3, len: f64, st: LineStyle) {
    let (tail, tip) = if d.dot(n) < 0.0 || n == Vec3::ZERO {
        (at - d * len, at)
    } else {
        (at, at + d * len)
    };
    out.polyline(&[tail, tip], st, None);
    let (u, v) = frame(d);
    let back = tip - d * (len * 0.28);
    for w in [u, v] {
        out.polyline(
            &[back + w * (len * 0.12), tip, back - w * (len * 0.12)],
            st,
            None,
        );
    }
}

/// Number of overlay primitives [`draw`] adds for `glyph`.
pub fn primitive_count(glyph: &SimGlyph) -> usize {
    let a = glyph.anchors.len();
    match glyph.kind {
        BcKind::Fixed => 3 * a,
        BcKind::Pin => glyph.circles.len(),
        BcKind::Frictionless => 2 * a,
        BcKind::Symmetry => 3 * a,
        BcKind::Force | BcKind::Pressure | BcKind::Bearing | BcKind::Gravity => {
            3 * glyph.arrows.len() + glyph.circles.len()
        }
    }
}

/// Draws `set` into `out` (see the module docs).
pub fn draw(set: &GlyphSet, out: &mut OverlayList) {
    let l = set.size;
    for g in &set.glyphs {
        let color = match g.kind {
            BcKind::Gravity => GRAVITY_COLOR,
            k if k.is_load() => LOAD_COLOR,
            _ => CONSTRAINT_COLOR,
        };
        let st = style(color);
        match g.kind {
            BcKind::Fixed => {
                // Three short parallel strokes on the face (hatching).
                for (p, n) in &g.anchors {
                    let (t1, t2) = frame(*n);
                    let lift = *n * (l * 0.02);
                    let diag = (t1 + t2).normalize() * (l * 0.18);
                    for k in [-1.0, 0.0, 1.0] {
                        let c = *p + lift + (t1 - t2).normalize() * (k * l * 0.16);
                        out.polyline(&[c - diag, c + diag], st, None);
                    }
                }
            }
            BcKind::Pin => {
                for (c, a, r) in &g.circles {
                    circle(out, *c, *a, *r, st);
                }
            }
            BcKind::Frictionless => {
                // A roller on the face: a wheel standing on a short ground line.
                for (p, n) in &g.anchors {
                    let (t1, _) = frame(*n);
                    let r = l * 0.14;
                    circle(out, *p + *n * r, t1.cross(*n).normalize_or_zero(), r, st);
                    out.polyline(&[*p - t1 * (l * 0.25), *p + t1 * (l * 0.25)], st, None);
                }
            }
            BcKind::Symmetry => {
                // A tick along the normal with two short bars (‖ through the plane).
                for (p, n) in &g.anchors {
                    let (t1, _) = frame(*n);
                    let h = l * 0.3;
                    out.polyline(&[*p - *n * h, *p + *n * h], st, None);
                    for s in [-1.0, 1.0] {
                        let c = *p + *n * (s * h * 0.5);
                        out.polyline(&[c - t1 * (l * 0.12), c + t1 * (l * 0.12)], st, None);
                    }
                }
            }
            BcKind::Force | BcKind::Pressure | BcKind::Bearing | BcKind::Gravity => {
                let len = if g.kind == BcKind::Gravity {
                    l * 2.0
                } else {
                    l
                };
                for (p, d) in &g.arrows {
                    let n = g
                        .anchors
                        .iter()
                        .find(|(q, _)| (*q - *p).length_squared() == 0.0)
                        .map_or(Vec3::ZERO, |(_, n)| *n);
                    if g.kind == BcKind::Gravity {
                        arrow(out, *p - *d * (len * 0.5), *d, Vec3::ZERO, len, st);
                    } else {
                        arrow(out, *p, *d, n, len, st);
                    }
                }
                for (c, a, r) in &g.circles {
                    circle(out, *c, *a, *r, st);
                }
            }
        }
    }
}

/// A plain-text dump of `set` for snapshot tests: one line per glyph with its marks rounded to
/// 1e-4 mm (directions to 1e-6).
pub fn snapshot(set: &GlyphSet) -> String {
    use std::fmt::Write as _;
    let p = |v: Vec3| format!("({:.4}, {:.4}, {:.4})", v.x, v.y, v.z);
    let d = |v: Vec3| format!("({:.6}, {:.6}, {:.6})", v.x, v.y, v.z);
    let mut s = String::new();
    let _ = writeln!(s, "size = {:.4}", set.size);
    for g in &set.glyphs {
        let _ = writeln!(s, "[{} {:?} {:?}]", g.name, g.kind, g.item);
        for (a, n) in &g.anchors {
            let _ = writeln!(s, "  anchor {} n {}", p(*a), d(*n));
        }
        for (a, v) in &g.arrows {
            let _ = writeln!(s, "  arrow {} d {}", p(*a), d(*v));
        }
        for (c, a, r) in &g.circles {
            let _ = writeln!(s, "  circle {} axis {} r {:.4}", p(*c), d(*a), r);
        }
    }
    s
}

/// True if every point of `tri` set lies within `tol` of the plane through `origin` with
/// normal `n` (a test helper for glyphs that follow planar faces).
pub fn on_plane(points: &[Point3], origin: Point3, n: Vec3, tol: f64) -> bool {
    points.iter().all(|p| (*p - origin).dot(n).abs() <= tol)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::float_cmp, reason = "exact test values")]

    use super::*;

    #[test]
    fn anchors_are_spread_and_deterministic() {
        // A 10 x 10 square in z = 0 made of 200 triangles.
        let mut tris = Vec::new();
        for i in 0..10 {
            for j in 0..10 {
                let (x, y) = (f64::from(i), f64::from(j));
                let a = Point3::new(x, y, 0.0);
                let b = Point3::new(x + 1.0, y, 0.0);
                let c = Point3::new(x + 1.0, y + 1.0, 0.0);
                let d = Point3::new(x, y + 1.0, 0.0);
                tris.push([a, b, c]);
                tris.push([a, c, d]);
            }
        }
        let a1 = anchors(&tris, 1.0);
        let a2 = anchors(&tris, 1.0);
        assert_eq!(a1, a2);
        assert_eq!(a1.len(), MAX_ANCHORS);
        assert!(a1.iter().all(|(p, n)| p.z == 0.0 && *n == Vec3::Z));
        // Spread: the anchors reach near every corner.
        for corner in [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0), (10.0, 10.0)] {
            let c = Point3::new(corner.0, corner.1, 0.0);
            let near = a1
                .iter()
                .map(|(p, _)| (*p - c).length())
                .fold(f64::INFINITY, f64::min);
            assert!(near < 2.0, "an anchor near {c:?}: {near}");
        }
        // A large glyph size on a small face gives fewer anchors.
        assert!(anchors(&tris, 20.0).len() < 3);
    }

    #[test]
    fn glyph_sizes_snap_to_1_2_5() {
        assert_eq!(nice_floor(6.9455), 5.0);
        assert_eq!(nice_floor(7.2), 5.0);
        assert_eq!(nice_floor(19.0), 10.0);
        assert_eq!(nice_floor(0.031), 0.02);
        assert_eq!(nice_floor(f64::NAN), 1e-3);
    }

    #[test]
    fn arrows_touch_the_face() {
        let mut out = OverlayList::new();
        let st = style(LOAD_COLOR);
        arrow(&mut out, Point3::ZERO, Vec3::NEG_Z, Vec3::Z, 2.0, st);
        assert_eq!(out.primitive_count(), 3);
        assert_eq!(frame(Vec3::Z).0.dot(Vec3::Z), 0.0);
    }

    #[test]
    fn edges_and_vertices_anchor_on_their_points() {
        let p = Point3::new(1.0, 2.0, 3.0);
        let q = Point3::new(3.0, 2.0, 3.0);
        let a = anchors(&[[p, q, q]], 10.0);
        assert_eq!(a, vec![(Point3::new(2.0, 2.0, 3.0), Vec3::ZERO)]);
        // A long edge gets several marks along it.
        let long = anchors(&[[p, p + Vec3::X * 40.0, p + Vec3::X * 40.0]], 2.0);
        assert!(long.len() > 5 && long.iter().all(|(a, _)| a.y == 2.0 && a.z == 3.0));
        // So does a face of two large triangles.
        let s = Point3::ZERO;
        let quad = [
            [s, s + Vec3::X * 40.0, s + Vec3::new(40.0, 20.0, 0.0)],
            [s, s + Vec3::new(40.0, 20.0, 0.0), s + Vec3::Y * 20.0],
        ];
        assert_eq!(anchors(&quad, 4.0).len(), MAX_ANCHORS);
        let v = anchors(&[[p, p, p]], 0.1);
        assert_eq!(v, vec![(p, Vec3::ZERO)]);
    }
}
