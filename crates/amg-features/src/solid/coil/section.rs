//! The cross-sections of coils and pipes (S04 SOL-19, Fusion's "Section"): a circle, a square
//! or an equilateral triangle of a given size, placed in the plane normal to the path.
//!
//! Local coordinates: `a` along the section's "out" axis (away from the coil axis; for a pipe a
//! fixed side of the path) and `b` along its "up" axis. Every section is symmetric in `b` and
//! centred on its box: `a`, `b` in `[−e/2, e/2]`.
//!
//! - Circular: diameter `s`; one edge (tag 0).
//! - Square: side `s`; edges 0 out, 1 up, 2 in, 3 down.
//! - Triangle (external): side `s` along `b` on the inner side, the apex pointing out (a thread
//!   tooth on a bolt). Height `h = s·√3/2`. Edges 0 lower flank, 1 upper flank, 2 base.
//! - Triangle (internal): the same triangle with its apex pointing in.

use std::f64::consts::{PI, TAU};

use amg_brep::geom::{Curve3, CurveSeg, Tag};
use amg_core::{Dir3, Plane, Point3, Tolerance, Vec3};
use serde::{Deserialize, Serialize};

/// The section shape of a coil or pipe.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CoilSection {
    /// A circle; the size is its diameter.
    #[default]
    Circular,
    /// A square; the size is its side.
    Square,
    /// An equilateral triangle pointing away from the axis; the size is its side.
    TriangleExternal,
    /// An equilateral triangle pointing towards the axis; the size is its side.
    TriangleInternal,
}

/// Where a coil's section sits relative to the coil diameter.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SectionPosition {
    /// Inside the diameter: its outer side touches it.
    Inside,
    /// Centred on the diameter.
    #[default]
    OnCenter,
    /// Outside the diameter: its inner side touches it.
    Outside,
}

const SQRT3: f64 = 1.732_050_807_568_877_2;

/// The plane of a section and its axes, in world space.
#[derive(Copy, Clone, Debug)]
pub(crate) struct SectionFrame {
    /// The centre of the section's box (on the path).
    pub(crate) centre: Point3,
    /// The path tangent: the section's normal.
    pub(crate) normal: Vec3,
    /// The "out" axis (`a`), unit, normal to `normal`.
    pub(crate) out: Vec3,
    /// The "up" axis (`b`), unit, `normal × out`.
    pub(crate) up: Vec3,
}

impl SectionFrame {
    /// The frame at `centre` with normal `tangent` whose out axis is `out_hint` made normal to
    /// the tangent. `None` when the hint is (nearly) parallel to the tangent.
    pub(crate) fn new(centre: Point3, tangent: Vec3, out_hint: Vec3) -> Option<SectionFrame> {
        let normal = tangent.try_normalize()?;
        let out = (out_hint - normal * out_hint.dot(normal)).try_normalize()?;
        let up = normal.cross(out).normalize();
        Some(SectionFrame {
            centre,
            normal,
            out,
            up,
        })
    }

    fn at(&self, a: f64, b: f64) -> Point3 {
        self.centre + self.out * a + self.up * b
    }
}

impl CoilSection {
    /// Extent along the out axis for size `s`, mm.
    pub fn radial_extent(self, s: f64) -> f64 {
        match self {
            CoilSection::Circular | CoilSection::Square => s,
            CoilSection::TriangleExternal | CoilSection::TriangleInternal => s * SQRT3 / 2.0,
        }
    }

    /// Extent along the up axis for size `s`, mm.
    pub fn axial_extent(self, s: f64) -> f64 {
        s
    }

    /// Area for size `s`, mm².
    pub fn area(self, s: f64) -> f64 {
        match self {
            CoilSection::Circular => PI * s * s / 4.0,
            CoilSection::Square => s * s,
            CoilSection::TriangleExternal | CoilSection::TriangleInternal => SQRT3 / 4.0 * s * s,
        }
    }

    /// The centroid's `a` (out-axis coordinate) for size `s`, mm: a triangle's centroid is a
    /// third of its height from its base.
    pub fn centroid_out(self, s: f64) -> f64 {
        let h = self.radial_extent(s);
        match self {
            CoilSection::Circular | CoilSection::Square => 0.0,
            CoilSection::TriangleExternal => -h / 6.0,
            CoilSection::TriangleInternal => h / 6.0,
        }
    }

    /// The size of the same shape offset inwards by `t` (the bore of a hollow pipe): a circle
    /// or square loses `2t`, a triangle `2√3·t` (its inradius loses `t`).
    pub fn inset(self, s: f64, t: f64) -> f64 {
        match self {
            CoilSection::Circular | CoilSection::Square => s - 2.0 * t,
            CoilSection::TriangleExternal | CoilSection::TriangleInternal => s - 2.0 * SQRT3 * t,
        }
    }

    /// The section's corners in `(a, b)`, in edge order (empty for the circle).
    fn corners(self, s: f64) -> Vec<(f64, f64)> {
        let (e, h) = (s / 2.0, self.radial_extent(s) / 2.0);
        match self {
            CoilSection::Circular => Vec::new(),
            CoilSection::Square => vec![(e, -e), (e, e), (-e, e), (-e, -e)],
            CoilSection::TriangleExternal => vec![(-h, -e), (h, 0.0), (-h, e)],
            CoilSection::TriangleInternal => vec![(h, -e), (-h, 0.0), (h, e)],
        }
    }

    /// The boundary of the section of size `s` on `frame`, edge `i` tagged `Tag(i)`.
    ///
    /// # Errors
    /// A message when the frame can't hold a circle (degenerate axes).
    pub(crate) fn segs(self, s: f64, frame: &SectionFrame) -> Result<Vec<CurveSeg>, String> {
        if self == CoilSection::Circular {
            let tol = Tolerance::DEFAULT;
            let normal = Dir3::new(frame.normal, &tol).ok_or("the section has no normal")?;
            let plane = Plane::from_normal_x(frame.centre, normal, frame.out, &tol)
                .map_err(|e| e.to_string())?;
            return Ok(vec![CurveSeg {
                curve: Curve3::Circle {
                    frame: plane,
                    radius: s / 2.0,
                },
                t0: 0.0,
                t1: TAU,
                tag: Tag(0),
            }]);
        }
        let c = self.corners(s);
        let mut out = Vec::with_capacity(c.len());
        for i in 0..c.len() {
            let (p, q) = (
                frame.at(c[i].0, c[i].1),
                frame.at(c[(i + 1) % c.len()].0, c[(i + 1) % c.len()].1),
            );
            let d = q - p;
            let dir = Dir3::new(d, &Tolerance::DEFAULT).ok_or("the section is too small")?;
            out.push(CurveSeg {
                curve: Curve3::Line { origin: p, dir },
                t0: 0.0,
                t1: d.length(),
                tag: Tag(i as u64),
            });
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Area and centroid of the corners by the shoelace formula.
    fn polygon(c: &[(f64, f64)]) -> (f64, f64) {
        let (mut area, mut ca) = (0.0, 0.0);
        for i in 0..c.len() {
            let (p, q) = (c[i], c[(i + 1) % c.len()]);
            let cross = p.0 * q.1 - q.0 * p.1;
            area += cross / 2.0;
            ca += (p.0 + q.0) * cross / 6.0;
        }
        (area.abs(), ca / area)
    }

    #[test]
    fn polygon_sections_match_their_area_extent_and_centroid() {
        for sec in [
            CoilSection::Square,
            CoilSection::TriangleExternal,
            CoilSection::TriangleInternal,
        ] {
            let s = 3.0;
            let c = sec.corners(s);
            let (area, ca) = polygon(&c);
            assert!((area - sec.area(s)).abs() < 1e-12, "{sec:?}");
            assert!((ca - sec.centroid_out(s)).abs() < 1e-12, "{sec:?}");
            let (lo, hi) = c.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| {
                (lo.min(p.0), hi.max(p.0))
            });
            assert!((hi - lo - sec.radial_extent(s)).abs() < 1e-12, "{sec:?}");
            assert!((lo + hi).abs() < 1e-12, "{sec:?} is centred");
            let (blo, bhi) = c.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| {
                (lo.min(p.1), hi.max(p.1))
            });
            assert!((bhi - blo - sec.axial_extent(s)).abs() < 1e-12, "{sec:?}");
        }
        // The external triangle points out, the internal one in.
        assert!(CoilSection::TriangleExternal.corners(2.0)[1].0 > 0.0);
        assert!(CoilSection::TriangleInternal.corners(2.0)[1].0 < 0.0);
    }

    #[test]
    fn insets_keep_the_wall_thickness() {
        // A triangle's inradius is s/(2√3): the inset one is `t` smaller.
        let (s, t) = (6.0, 0.5);
        let r = |s: f64| s / (2.0 * SQRT3);
        let inner = CoilSection::TriangleExternal.inset(s, t);
        assert!((r(s) - r(inner) - t).abs() < 1e-12);
        assert!((CoilSection::Circular.inset(s, t) - 5.0).abs() < 1e-12);
    }

    #[test]
    fn segments_close_the_boundary() {
        let f = SectionFrame::new(Point3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).unwrap();
        for sec in [
            CoilSection::Square,
            CoilSection::TriangleExternal,
            CoilSection::TriangleInternal,
        ] {
            let segs = sec.segs(2.0, &f).unwrap();
            for (i, s) in segs.iter().enumerate() {
                let Curve3::Line { origin, dir } = &s.curve else {
                    panic!("lines")
                };
                let end = *origin + dir.get() * s.t1;
                let next = match &segs[(i + 1) % segs.len()].curve {
                    Curve3::Line { origin, .. } => *origin,
                    _ => unreachable!(),
                };
                assert!((end - next).length() < 1e-12);
                assert_eq!(s.tag, Tag(i as u64));
            }
        }
        let c = CoilSection::Circular.segs(2.0, &f).unwrap();
        assert!(
            matches!(c[0].curve, Curve3::Circle { radius, .. } if (radius - 1.0).abs() < 1e-12)
        );
    }
}
