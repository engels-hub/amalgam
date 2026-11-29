//! Sweeps through placed sections: guide rails with profile scaling (`Scale`, `Stretch`) and
//! twist combined with taper. OCCT's pipe shell can't combine a scale law with a guide or a
//! twist, so the feature places the profile itself at sampled path positions and lofts
//! through the sections, one loft per path curve.
//!
//! At arc length `s` the section frame is `(u, w, T)`: `T` the path tangent, `u` the unit
//! direction from the path point `P(s)` to where the rail crosses the path's normal plane, and
//! `w = T × u`. A profile point `p` goes to `P(s) + F(s) · S(s) · F(0)ᵀ (p − P(0))` with
//! `S = diag(f, f, 1)` (scale) or `diag(f, 1, 1)` (stretch, along the rail direction only) and
//! `f = |rail(s) − P(s)| / |rail(0) − P(0)|`.
//!
//! Twist with taper has no rail: `u` is carried along the path with the least rotation (double
//! reflection, Wang et al. 2008) and turned by `twist·s/L` about `T`, and
//! `f = 1 + (f_end − 1)·s/L`.

use amg_brep::geom::{BSplineCurveData, Curve3, CurveSeg};
use amg_brep::nurbs_conv::curve_seg_to_nurbs;
use amg_core::{Point3, Vec3};
use amg_doc::FeatureError;

use super::path::{Chain, GAP, invalid};

/// Sections per path curve (plus one).
pub(super) const SECTIONS: u32 = 32;
/// Twist (rad) between two sections of a twisted sweep, at most.
const TWIST_STEP: f64 = 0.1;
/// Most sections per path curve.
const MAX_SECTIONS: u32 = 512;
/// Frame transport steps between two sections.
const TRANSPORT_STEPS: u32 = 16;
/// Rail samples that bracket the crossings of a normal plane.
const RAIL_SAMPLES: u32 = 2000;
/// A path with a corner sharper than this (rad) can't carry a scaled section.
const CORNER: f64 = 1e-3;

/// The section frame at one path position.
#[derive(Clone, Copy, Debug)]
struct Frame {
    p: Point3,
    u: Vec3,
    w: Vec3,
    t: Vec3,
    /// The section's size here: the distance to the rail, or the taper factor.
    d: f64,
}

/// The profile placement at one path position.
#[derive(Clone, Copy, Debug)]
pub(super) struct Placement {
    from: Frame,
    to: Frame,
    stretch: bool,
}

impl Placement {
    pub(super) fn point(&self, p: Point3) -> Point3 {
        let r = p - self.from.p;
        let f = self.to.d / self.from.d;
        let a = r.dot(self.from.u) * f;
        let b = r.dot(self.from.w) * if self.stretch { 1.0 } else { f };
        let c = r.dot(self.from.t);
        self.to.p + self.to.u * a + self.to.w * b + self.to.t * c
    }

    /// `seg` placed here, as an exact B-spline (an affine image of a NURBS is a NURBS).
    ///
    /// # Errors
    /// `Invalid { field: "profiles" }` for a curve without a NURBS form.
    pub(super) fn segment(&self, seg: &CurveSeg) -> Result<CurveSeg, FeatureError> {
        let n = curve_seg_to_nurbs(seg)
            .map_err(|e| invalid("profiles", format!("a profile curve can't be used: {e}")))?;
        let (t0, t1) = n.domain();
        let mut data = BSplineCurveData::from(&n);
        for p in &mut data.poles {
            *p = self.point(*p);
        }
        Ok(CurveSeg {
            curve: Curve3::BSpline(data),
            t0,
            t1,
            tag: seg.tag,
        })
    }
}

/// The rail crossing of a normal plane, followed along the path.
struct Rail<'a> {
    chain: &'a Chain,
    samples: Vec<(f64, Point3)>,
    /// The arc length of the last crossing.
    at: Option<f64>,
}

impl<'a> Rail<'a> {
    fn new(chain: &'a Chain) -> Rail<'a> {
        let l = chain.length();
        let samples = (0..=RAIL_SAMPLES)
            .map(|i| {
                let r = l * f64::from(i) / f64::from(RAIL_SAMPLES);
                (r, chain.point(r))
            })
            .collect();
        Rail {
            chain,
            samples,
            at: None,
        }
    }

    /// The rail point in the plane through `p` with normal `t`: the crossing nearest (along
    /// the rail) to the previous one, at the start the one nearest to `p`.
    fn crossing(&mut self, p: Point3, t: Vec3) -> Option<Point3> {
        let g = |q: Point3| (q - p).dot(t);
        let mut found: Vec<f64> = Vec::new();
        for (i, w) in self.samples.windows(2).enumerate() {
            let ((r0, q0), (r1, q1)) = (w[0], w[1]);
            let (a, b) = (g(q0), g(q1));
            if i == 0 && a.abs() <= GAP {
                found.push(r0);
            }
            if i + 2 == self.samples.len() && b.abs() <= GAP {
                found.push(r1);
            }
            if a == 0.0 || a * b < 0.0 {
                let (mut lo, mut hi) = (r0, r1);
                if a != 0.0 {
                    for _ in 0..60 {
                        let mid = 0.5 * (lo + hi);
                        if g(self.chain.point(mid)) * a > 0.0 {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    found.push(0.5 * (lo + hi));
                } else {
                    found.push(r0);
                }
            }
        }
        let r = match self.at {
            Some(prev) => found
                .into_iter()
                .min_by(|a, b| (a - prev).abs().total_cmp(&(b - prev).abs())),
            None => found.into_iter().min_by(|a, b| {
                (self.chain.point(*a) - p)
                    .length()
                    .total_cmp(&(self.chain.point(*b) - p).length())
            }),
        }?;
        self.at = Some(r);
        Some(self.chain.point(r))
    }
}

/// Fails for a path with a corner: placed sections need a tangent-continuous path.
fn check_corners(path: &Chain) -> Result<(), FeatureError> {
    for w in path.segs.windows(2) {
        let angle = w[0].tangent(w[0].length()).angle_between(w[1].tangent(0.0));
        if angle > CORNER {
            return Err(invalid(
                "path",
                "this sweep needs a path without corners (tangent-continuous curves)",
            ));
        }
    }
    Ok(())
}

/// The placements of a twisted and tapered sweep: the profile turns by `twist` rad and grows
/// to `end` times its size over the path, starting from the direction `x`.
///
/// # Errors
/// `Invalid` for a path with a corner or a twist too large to sample.
pub(super) fn twisted(
    path: &Chain,
    twist: f64,
    end: f64,
    x: Vec3,
) -> Result<Vec<Vec<Placement>>, FeatureError> {
    check_corners(path)?;
    let total = path.length();
    let Some(head) = path.segs.first() else {
        return Err(invalid("path", "select at least one path curve"));
    };
    let (mut p, mut t) = (head.point(0.0), head.tangent(0.0));
    // A start direction normal to the path.
    let mut u = (x - t * x.dot(t)).normalize_or_zero();
    if u == Vec3::ZERO {
        u = t.any_orthonormal_vector();
    }
    let mut first: Option<Frame> = None;
    let mut done = 0.0;
    let mut out = Vec::with_capacity(path.segs.len());
    for seg in &path.segs {
        let wanted = ((twist * seg.length() / total).abs() / TWIST_STEP).ceil();
        if wanted > f64::from(MAX_SECTIONS) {
            return Err(invalid("twist", "the twist is too large for this path"));
        }
        let mut sections = SECTIONS;
        while f64::from(sections) < wanted {
            sections += 1;
        }
        let mut row = Vec::with_capacity(sections as usize + 1);
        for i in 0..=sections {
            let steps = if i == 0 { 1 } else { TRANSPORT_STEPS };
            for j in 1..=steps {
                let k = if i == 0 { 0 } else { (i - 1) * steps + j };
                let s = seg.length() * f64::from(k) / f64::from(sections * steps);
                let (q, next) = (seg.point(s), seg.tangent(s));
                u = transport(u, p, t, q, next);
                (p, t) = (q, next);
            }
            let s = done + seg.length() * f64::from(i) / f64::from(sections);
            let angle = twist * s / total;
            let turned = u * angle.cos() + t.cross(u) * angle.sin();
            let to = Frame {
                p,
                u: turned,
                w: t.cross(turned),
                t,
                d: 1.0 + (end - 1.0) * s / total,
            };
            let from = *first.get_or_insert(to);
            row.push(Placement {
                from,
                to,
                stretch: false,
            });
        }
        done += seg.length();
        out.push(row);
    }
    Ok(out)
}

/// `u` (normal to `t` at `p`) carried to `q` with tangent `next` by two reflections.
fn transport(u: Vec3, p: Point3, t: Vec3, q: Point3, next: Vec3) -> Vec3 {
    let reflect = |v: Vec3, n: Vec3| {
        let c = n.length_squared();
        if c > 0.0 {
            v - n * (2.0 / c * n.dot(v))
        } else {
            v
        }
    };
    let v1 = q - p;
    let (u1, t1) = (reflect(u, v1), reflect(t, v1));
    let u2 = reflect(u1, next - t1);
    (u2 - next * u2.dot(next)).normalize_or_zero()
}

/// The placements of every path curve of `path` (`SECTIONS + 1` each, ends included).
///
/// # Errors
/// `Invalid` for a path with a corner, a rail that doesn't reach the whole path or meets it.
pub(super) fn placements(
    path: &Chain,
    rail: &Chain,
    stretch: bool,
    tol: f64,
) -> Result<Vec<Vec<Placement>>, FeatureError> {
    check_corners(path)?;
    let mut follow = Rail::new(rail);
    let mut first: Option<Frame> = None;
    let mut out = Vec::with_capacity(path.segs.len());
    for seg in &path.segs {
        let mut row = Vec::with_capacity(SECTIONS as usize + 1);
        for i in 0..=SECTIONS {
            let s = seg.length() * f64::from(i) / f64::from(SECTIONS);
            let (p, t) = (seg.point(s), seg.tangent(s));
            let q = follow.crossing(p, t).ok_or_else(|| {
                invalid("rail", "the guide rail doesn't reach along the whole path")
            })?;
            let v = q - p;
            let v = v - t * v.dot(t);
            let d = v.length();
            if !(d.is_finite() && d > tol.max(GAP)) {
                return Err(invalid("rail", "the guide rail must not touch the path"));
            }
            let u = v / d;
            let to = Frame {
                p,
                u,
                w: t.cross(u),
                t,
                d,
            };
            let from = *first.get_or_insert(to);
            row.push(Placement { from, to, stretch });
        }
        out.push(row);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::super::path::{Anchor, Seg};
    use super::*;
    use amg_brep::geom::Tag;
    use amg_core::{Dir3, Plane};

    fn line(a: [f64; 3], b: [f64; 3]) -> Chain {
        let (a, b) = (Point3::from_array(a), Point3::from_array(b));
        let dir = Dir3::new_unchecked((b - a).normalize());
        let seg = Seg::new(
            Curve3::Line { origin: a, dir },
            0.0,
            (b - a).length(),
            Tag(0),
            "path",
        )
        .unwrap();
        let anchor = Anchor {
            plane: Plane::XY,
            centre: Point3::ZERO,
        };
        Chain::order(&[seg], &anchor, "path").unwrap()
    }

    #[test]
    fn a_diverging_rail_scales_or_stretches() {
        let path = line([0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let rail = line([2.0, 0.0, 0.0], [4.0, 0.0, 10.0]);
        let p = Point3::new(1.0, 1.0, 0.0);
        let scale = placements(&path, &rail, false, 1e-7).unwrap();
        let end = scale[0][SECTIONS as usize].point(p);
        assert!(
            (end - Point3::new(2.0, 2.0, 10.0)).length() < 1e-9,
            "{end:?}"
        );
        let stretch = placements(&path, &rail, true, 1e-7).unwrap();
        let end = stretch[0][SECTIONS as usize].point(p);
        assert!(
            (end - Point3::new(2.0, 1.0, 10.0)).length() < 1e-9,
            "{end:?}"
        );
        let start = stretch[0][0].point(p);
        assert!((start - p).length() < 1e-12);
    }

    #[test]
    fn twist_and_taper_turn_and_grow_the_section() {
        let path = line([0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let rows = twisted(&path, std::f64::consts::FRAC_PI_2, 2.0, Vec3::X).unwrap();
        let end = rows[0][SECTIONS as usize].point(Point3::new(1.0, 0.0, 0.0));
        assert!(
            (end - Point3::new(0.0, 2.0, 10.0)).length() < 1e-9,
            "{end:?}"
        );
        assert!(twisted(&path, 1e4, 1.0, Vec3::X).is_err());
    }

    #[test]
    fn a_short_or_touching_rail_is_refused() {
        let path = line([0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let short = line([2.0, 0.0, 0.0], [2.0, 0.0, 5.0]);
        let err = placements(&path, &short, false, 1e-7).unwrap_err();
        assert!(err.to_string().contains("reach"), "{err}");
        let touching = line([0.0, 0.0, 0.0], [4.0, 0.0, 10.0]);
        let err = placements(&path, &touching, false, 1e-7).unwrap_err();
        assert!(err.to_string().contains("touch"), "{err}");
    }
}
