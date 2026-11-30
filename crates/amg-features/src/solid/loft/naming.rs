//! Loft face names (naming note §5.2, "Loft"): `Lateral#k`, `k` the segment index in the first
//! curve section's loop after S20's correspondence (`robust::loft::prepare`), from the source of
//! the section curve that segment lies on; `LoftCap#0` (first section) and `LoftCap#1` (last)
//! from the section's cap source. Rails and the centerline generate no faces.
//!
//! S20's builder history relates no input edge to its faces (KH-08 leftover), so the lateral
//! index is found geometrically: every edge of a lateral face is matched to the prepared
//! segment (of any section) its midpoint lies on, which gives the face's column `k`. Caps come
//! from the builder's roles (`LoftSection { index }`, or `StartCap` / `EndCap` of the
//! `MakePipeShell` fallback).

use amg_brep::{BrepKernel, OpRole, Shape, SubKind};
use amg_core::Point3;
use amg_doc::naming::{NameSource, Role};
use amg_doc::{BodyNaming, FeatureError, FeatureOutput, RecomputeCtx, TopoKind};
use amg_nurbs::NurbsCurve3;
use amg_nurbs::skin::Section;

use super::section::Resolved;
use crate::solid::common::finish_naming;
use crate::solid::sweep::path::Seg;

/// Samples per curve for the closest-point search.
const SAMPLES: u32 = 48;
/// Golden-section refinement steps.
const REFINE: u32 = 40;

/// The distance from `p` to the curve `f` over `[a, b]` (sampling, then golden-section search
/// around the best sample).
fn distance(p: Point3, a: f64, b: f64, f: &dyn Fn(f64) -> Point3) -> f64 {
    let at = |i: u32| a + (b - a) * f64::from(i) / f64::from(SAMPLES);
    let mut best = (f64::INFINITY, 0);
    for i in 0..=SAMPLES {
        let d = (f(at(i)) - p).length();
        if d < best.0 {
            best = (d, i);
        }
    }
    let (mut lo, mut hi) = (at(best.1.saturating_sub(1)), at((best.1 + 1).min(SAMPLES)));
    let g = (5f64.sqrt() - 1.0) / 2.0;
    let d = |t: f64| (f(t) - p).length();
    let mut x1 = hi - g * (hi - lo);
    let mut x2 = lo + g * (hi - lo);
    let (mut d1, mut d2) = (d(x1), d(x2));
    for _ in 0..REFINE {
        if d1 < d2 {
            hi = x2;
            x2 = x1;
            d2 = d1;
            x1 = hi - g * (hi - lo);
            d1 = d(x1);
        } else {
            lo = x1;
            x1 = x2;
            d1 = d2;
            x2 = lo + g * (hi - lo);
            d2 = d(x2);
        }
    }
    best.0.min(d1).min(d2)
}

fn curve_distance(p: Point3, c: &NurbsCurve3) -> f64 {
    let (a, b) = c.domain();
    distance(p, a, b, &|t| c.eval(t))
}

fn seg_distance(p: Point3, s: &Seg) -> f64 {
    distance(p, 0.0, s.length(), &|t| s.point(t))
}

fn midpoint(c: &NurbsCurve3) -> Point3 {
    let (a, b) = c.domain();
    c.eval(0.5 * (a + b))
}

/// The face names of a loft result.
pub(super) struct Namer<'a> {
    /// The prepared sections (guide-free correspondence), one per input section.
    pub(super) prepared: &'a [Section],
    /// The resolved sections, in input order.
    pub(super) sections: &'a [Resolved],
}

impl Namer<'_> {
    /// The first curve section (the lateral index base).
    fn base(&self) -> Option<usize> {
        self.prepared
            .iter()
            .position(|s| matches!(s, Section::Chain(_)))
    }

    /// The source of lateral column `k`: the base section curve that segment `k`'s midpoint
    /// lies on.
    fn lateral_source(&self, k: usize) -> Option<NameSource> {
        let b = self.base()?;
        let Section::Chain(c) = &self.prepared[b] else {
            return None;
        };
        let m = midpoint(c.get(k)?);
        self.sections[b]
            .originals
            .iter()
            .map(|o| (seg_distance(m, &o.seg), o))
            .min_by(|x, y| x.0.total_cmp(&y.0))
            .and_then(|(_, o)| o.source.clone())
    }

    /// The column of the prepared segment closest to `p` (any section), if within `tol`.
    fn column(&self, p: Point3, tol: f64) -> Option<usize> {
        let mut best: Option<(f64, usize)> = None;
        for s in self.prepared {
            let Section::Chain(c) = s else { continue };
            for (k, seg) in c.iter().enumerate() {
                let d = curve_distance(p, seg);
                if best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, k));
                }
            }
        }
        best.filter(|(d, _)| *d <= tol).map(|(_, k)| k)
    }

    /// The lateral column of face `f`: the most common column of its edges.
    fn face_column(&self, shape: &Shape, f: amg_brep::FaceId, tol: f64) -> Option<usize> {
        let mut votes: Vec<(usize, u32)> = Vec::new();
        for &e in shape.face_edges(f) {
            let Some((curve, t0, t1)) = shape.curve(e) else {
                continue;
            };
            let Ok(seg) = Seg::new(curve, t0, t1, amg_brep::geom::Tag(0), "sections") else {
                continue;
            };
            if let Some(k) = self.column(seg.point(0.5 * seg.length()), tol) {
                match votes.iter_mut().find(|(c, _)| *c == k) {
                    Some(v) => v.1 += 1,
                    None => votes.push((k, 1)),
                }
            }
        }
        votes.sort_by_key(|(k, n)| (std::cmp::Reverse(*n), *k));
        votes.first().map(|(k, _)| *k)
    }

    /// Names `shape` (the builder's result with its roles).
    pub(super) fn name(
        &self,
        ctx: &RecomputeCtx<'_>,
        k: &dyn BrepKernel,
        shape: &Shape,
        roles: &[(amg_brep::SubShape, OpRole)],
        out: &mut FeatureOutput,
    ) -> Result<BodyNaming, FeatureError> {
        let last = self.sections.len().saturating_sub(1);
        let cap_of = |i: usize| self.sections.get(i).and_then(|s| s.cap.clone());
        let tol = 1e-3 * (1.0 + shape.bbox().diagonal());
        let mut b = ctx.naming_builder();
        let mut stray = 0;
        for f in shape.faces() {
            let role = roles
                .iter()
                .find(|(s, _)| s.kind == SubKind::Face && s.index == f.0)
                .map(|(_, r)| r);
            let cap = match role {
                Some(OpRole::LoftSection { index }) => {
                    Some(if *index == 0 { (0, 0) } else { (1, last) })
                }
                Some(OpRole::StartCap) => Some((0, 0)),
                Some(OpRole::EndCap) => Some((1, last)),
                _ => None,
            };
            if let Some((n, section)) = cap {
                b.generated(
                    TopoKind::Face,
                    f.0,
                    Role::new("LoftCap", n),
                    cap_of(section),
                );
                continue;
            }
            match self.face_column(shape, f, tol) {
                Some(col) => {
                    let idx = u32::try_from(col).unwrap_or(u32::MAX);
                    b.generated(
                        TopoKind::Face,
                        f.0,
                        Role::new("Lateral", idx),
                        self.lateral_source(col),
                    );
                }
                None => {
                    // Not traceable to a section segment (should not happen): a role-only name.
                    b.generated(TopoKind::Face, f.0, Role::new("LoftFace", stray), None);
                    stray += 1;
                }
            }
        }
        finish_naming(b, k, shape, out)
    }
}
