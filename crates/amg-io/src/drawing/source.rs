//! Drawings from sketches and from planar B-rep faces.

use amg_core::units::LengthUnit;
use amg_mesh::Rgba8;
use amg_sketch::{EntityKind, Sketch};

use super::{Drawing2d, Layer, invalid};
use crate::error::IoError;

/// Layer of a sketch's normal curves.
pub const SKETCH_LAYER: &str = "sketch";
/// Layer of a sketch's construction curves.
pub const CONSTRUCTION_LAYER: &str = "construction";
/// Layer of a face's outer loop.
pub const OUTLINE_LAYER: &str = "outline";
/// Layer of a face's holes.
pub const HOLES_LAYER: &str = "holes";

const BLACK: Rgba8 = Rgba8([0, 0, 0, 255]);
const GREY: Rgba8 = Rgba8([128, 128, 128, 255]);

fn layer(name: &str, color: Rgba8, construction: bool) -> Layer {
    Layer {
        name: name.to_owned(),
        color,
        construction,
        curves: Vec::new(),
    }
}

/// All curves of `sketch` at its current parameter values, in sketch-plane coordinates:
/// [`SKETCH_LAYER`] and, for construction geometry, [`CONSTRUCTION_LAYER`]. Empty layers are
/// left out, points are not exported. The unit is mm; change [`Drawing2d::unit`] to write
/// another.
///
/// # Errors
/// [`IoError::InvalidScene`] if a curve entity cannot be evaluated (for example a spline with a
/// non-positive weight): nothing is dropped silently.
pub fn sketch_drawing(sketch: &Sketch) -> Result<Drawing2d, IoError> {
    let mut normal = layer(SKETCH_LAYER, BLACK, false);
    let mut construction = layer(CONSTRUCTION_LAYER, GREY, true);
    for (id, entity) in sketch.entities() {
        if matches!(entity.kind, EntityKind::Point { .. }) {
            continue;
        }
        let curve = sketch
            .curve(id)
            .ok_or_else(|| invalid(format!("sketch entity {id:?} cannot be evaluated")))?;
        let target = if entity.construction {
            &mut construction
        } else {
            &mut normal
        };
        target.curves.push(curve);
    }
    Ok(Drawing2d {
        unit: LengthUnit::Millimetre,
        layers: [normal, construction]
            .into_iter()
            .filter(|l| !l.curves.is_empty())
            .collect(),
    })
}

#[cfg(feature = "brep")]
pub use face::face_drawing;

#[cfg(feature = "brep")]
mod face {
    use amg_brep::geom::{BSplineCurveData, Curve3, CurveSeg, Surface};
    use amg_brep::{BrepKernel, FaceId, Shape, SubKind};
    use amg_core::{Plane, Point2, Point3, Segment2, Vec2};
    use amg_sketch::geom::{Arc2, BSpline2, Circle2, Curve2, EllipseArc2};
    use std::f64::consts::TAU;

    use super::{BLACK, Drawing2d, HOLES_LAYER, LengthUnit, OUTLINE_LAYER, invalid, layer};
    use crate::error::IoError;

    /// The boundary of a planar face, seen from outside the body: [`OUTLINE_LAYER`] holds the
    /// outer loop, [`HOLES_LAYER`] the other loops. Each loop's curves are consecutive and run
    /// head to tail.
    ///
    /// Drawing coordinates are the face plane's local `(u, v)`: the surface's own origin and `x`
    /// axis, with `y` chosen so that `x × y` is the face's outward normal. The unit is mm.
    ///
    /// # Errors
    /// [`IoError::InvalidScene`] if the face index is out of range, the face's surface is not an
    /// analytic plane or a loop does not close; [`IoError::Brep`] from the kernel.
    pub fn face_drawing<K: BrepKernel + ?Sized>(
        kernel: &K,
        shape: &Shape,
        face: FaceId,
    ) -> Result<Drawing2d, IoError> {
        if face.0 >= shape.count(SubKind::Face) {
            return Err(invalid(format!("the shape has no face {}", face.0)));
        }
        let Surface::Plane(mut plane) = shape.surface(face) else {
            return Err(invalid(format!("face {} is not planar", face.0)));
        };
        if shape.face_reversed(face) {
            plane.y = -plane.y;
            plane.normal = -plane.normal;
        }
        // The same slack `project_edges` links its segments with.
        let tol = 10.0 * shape.max_tolerance().max(1e-7);

        let mut outline = layer(OUTLINE_LAYER, BLACK, false);
        let mut holes = layer(HOLES_LAYER, BLACK, false);
        for (i, wire) in shape.face_wires(face).iter().enumerate() {
            let segs = kernel
                .project_edges(shape, wire, &plane)
                .map_err(|e| IoError::Brep(e.to_string()))?;
            check_closed(&segs, tol)
                .ok_or_else(|| invalid(format!("loop {i} of face {} is not closed", face.0)))?;
            let target = if i == 0 { &mut outline } else { &mut holes };
            for seg in &segs {
                target.curves.push(curve2(seg, &plane)?);
            }
        }
        Ok(Drawing2d {
            unit: LengthUnit::Millimetre,
            layers: [outline, holes]
                .into_iter()
                .filter(|l| !l.curves.is_empty())
                .collect(),
        })
    }

    /// `Some` if the segments are one head-to-tail loop.
    fn check_closed(segs: &[CurveSeg], tol: f64) -> Option<()> {
        let n = segs.len();
        if n == 0 {
            return None;
        }
        for (i, seg) in segs.iter().enumerate() {
            let gap = seg.end()?.distance(segs[(i + 1) % n].start()?);
            if gap > tol {
                return None;
            }
        }
        Some(())
    }

    /// A segment lying in `plane` as a curve in the plane's `(u, v)`.
    pub(super) fn curve2(seg: &CurveSeg, plane: &Plane) -> Result<Curve2, IoError> {
        let vector = |v: amg_core::Vec3| Vec2::new(v.dot(plane.x.get()), v.dot(plane.y.get()));
        let local = |p: Point3| vector(p - plane.origin);
        // Angles run the other way when the curve's frame is seen from behind.
        let turn = |frame: &Plane| 1.0f64.copysign(frame.normal.get().dot(plane.normal.get()));
        let (t0, t1) = (seg.t0, seg.t1);
        Ok(match &seg.curve {
            Curve3::Line { origin, dir } => Curve2::Line(Segment2 {
                a: local(*origin + dir.get() * t0),
                b: local(*origin + dir.get() * t1),
            }),
            Curve3::Circle { frame, radius } => {
                let center: Point2 = local(frame.origin);
                if (t1 - t0).abs() >= TAU - 1e-9 {
                    Curve2::Circle(Circle2 {
                        center,
                        radius: *radius,
                    })
                } else {
                    let x = vector(frame.x.get());
                    let sign = turn(frame);
                    Curve2::Arc(Arc2 {
                        center,
                        radius: *radius,
                        start_angle: x.y.atan2(x.x) + sign * t0,
                        sweep: sign * (t1 - t0),
                    })
                }
            }
            Curve3::Ellipse {
                frame,
                major_radius,
                minor_radius,
            } => {
                let sign = turn(frame);
                Curve2::Ellipse(EllipseArc2 {
                    center: local(frame.origin),
                    major: vector(frame.x.get()).normalize() * *major_radius,
                    minor_radius: *minor_radius,
                    t0: sign * t0,
                    t1: sign * t1,
                })
            }
            Curve3::BSpline(data) => Curve2::BSpline(bspline(data, t0, t1, local)?),
            Curve3::Other => return Err(invalid("an edge has no exportable curve")),
        })
    }

    fn bspline(
        data: &BSplineCurveData,
        t0: f64,
        t1: f64,
        local: impl Fn(Point3) -> Point2,
    ) -> Result<BSpline2, IoError> {
        if data.periodic || data.knots.len() != data.mults.len() {
            return Err(invalid("an edge has an unsupported B-spline form"));
        }
        let knots: Vec<f64> = data
            .knots
            .iter()
            .zip(&data.mults)
            .flat_map(|(&k, &m)| std::iter::repeat_n(k, m as usize))
            .collect();
        let first = knots.first().copied().unwrap_or(0.0);
        let poles: Vec<Point2> = data.poles.iter().map(|&p| local(p)).collect();
        let weights = data
            .weights
            .clone()
            .unwrap_or_else(|| vec![1.0; poles.len()]);
        let full = BSpline2::new(usize::from(data.degree), knots, poles, weights)
            .map_err(|e| invalid(format!("an edge's B-spline is not usable: {e}")))?;
        // `BSpline2` starts its parameter at 0; `trimmed` reverses when `t1 < t0`.
        Ok(full.trimmed(t0 - first, t1 - first))
    }

    #[cfg(test)]
    mod tests;
}
