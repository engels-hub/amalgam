//! Prepared chains as OCCT wires (KH-06's corpus stub, moved here by KH-08 for the
//! `ThruSections` fallback): a prepared segment that lies on the curve of an input edge (a whole
//! edge, a piece of one, or a merged run of edges on one line or circle) becomes an edge on
//! that curve, everything else a B-spline edge. OCCT's `ThruSections` fails on some loft stacks
//! whose circle and ellipse edges are given as their exact rational B-spline copies, while the
//! analytic originals loft (KH-06 log), so the wires keep the input geometry wherever they can.

use std::f64::consts::{PI, TAU};

use amg_core::{Point3, Tolerance};
use amg_nurbs::NurbsCurve3;
use amg_nurbs::skin::Section;

use crate::error::KResult;
use crate::geom::{Curve3, CurveSeg, Tag};
use crate::kernel::BrepKernel;
use crate::opts::LoftSection;
use crate::shape::{EdgeId, Shape};

/// An edge of an input section: its curve and, for B-splines, its exact NURBS.
pub(crate) type Original = (Curve3, Option<NurbsCurve3>);

/// The originals of `edges` of `s`.
pub(crate) fn originals_of_edges(
    s: &Shape,
    edges: impl IntoIterator<Item = EdgeId>,
) -> Vec<Original> {
    edges
        .into_iter()
        .filter_map(|e| {
            let (c, _, _) = s.curve(e)?;
            let n = match &c {
                Curve3::BSpline(_) => crate::nurbs_conv::edge_to_nurbs(s, e).ok(),
                _ => None,
            };
            Some((c, n))
        })
        .collect()
}

/// The originals of every edge of `w`.
pub(crate) fn originals_of(w: &Shape) -> Vec<Original> {
    originals_of_edges(w, w.edges())
}

/// The parameter of `p` on `c` and the point of `c` there (`None` for curves without a closed
/// form here).
fn on_curve(c: &Original, p: Point3) -> Option<(f64, Point3)> {
    match &c.0 {
        Curve3::Line { origin, dir } => {
            let t = (p - *origin).dot(dir.get());
            Some((t, *origin + dir.get() * t))
        }
        Curve3::Circle { frame, radius } => {
            let d = p - frame.origin;
            let t = d.dot(frame.y.get()).atan2(d.dot(frame.x.get()));
            Some((
                t,
                frame.origin + (frame.x.get() * t.cos() + frame.y.get() * t.sin()) * *radius,
            ))
        }
        Curve3::Ellipse {
            frame,
            major_radius,
            minor_radius,
        } => {
            let d = p - frame.origin;
            let t =
                (d.dot(frame.y.get()) / minor_radius).atan2(d.dot(frame.x.get()) / major_radius);
            Some((
                t,
                frame.origin
                    + frame.x.get() * (major_radius * t.cos())
                    + frame.y.get() * (minor_radius * t.sin()),
            ))
        }
        Curve3::BSpline(_) => {
            let cp = c.1.as_ref()?.closest_point(p, &Tolerance::DEFAULT);
            Some((cp.t, cp.point))
        }
        Curve3::Other => None,
    }
}

/// The edge for a prepared segment `c`: when `c` lies on the curve of one of `originals`, that
/// curve over the matching parameter range; otherwise `c` as a B-spline.
pub(crate) fn prepared_seg(c: &NurbsCurve3, originals: &[Original], tag: Tag) -> CurveSeg {
    let (a, b) = c.domain();
    let probes: Vec<Point3> = (0..=8)
        .map(|i| c.eval(a + (b - a) * f64::from(i) / 8.0))
        .collect();
    let close = 1e-7;
    for o in originals {
        let Some(params) = probes
            .iter()
            .map(|p| {
                on_curve(o, *p)
                    .filter(|(_, q)| q.distance(*p) <= close)
                    .map(|x| x.0)
            })
            .collect::<Option<Vec<f64>>>()
        else {
            continue;
        };
        let (ps, pq, pe) = (params[0], params[2], params[8]);
        let (t0, t1) = match o.0 {
            Curve3::Circle { .. } | Curve3::Ellipse { .. } => {
                let wrap = |x: f64| (x + PI).rem_euclid(TAU) - PI;
                let sign = wrap(pq - ps).signum();
                let mut span = (sign * (pe - ps)).rem_euclid(TAU);
                if span < 1e-9 {
                    span = TAU;
                }
                (ps, ps + sign * span)
            }
            _ => (ps, pe),
        };
        let seg = CurveSeg {
            curve: o.0.clone(),
            t0,
            t1,
            tag,
        };
        if let Ok(n) = crate::nurbs_conv::curve_seg_to_nurbs(&seg)
            && n.start().distance(probes[0]) <= close
            && n.end().distance(probes[8]) <= close
            && [0.25, 0.5, 0.75].iter().all(|f| {
                let (n0, n1) = n.domain();
                c.closest_point(n.eval(n0 + f * (n1 - n0)), &Tolerance::DEFAULT)
                    .distance
                    <= close
            })
        {
            return seg;
        }
    }
    CurveSeg {
        curve: Curve3::BSpline(c.into()),
        t0: a,
        t1: b,
        tag,
    }
}

/// The wires of `prepared` (one per chain section, built with [`prepared_seg`] against the
/// section's `originals`) and the `ThruSections` section list over them; a closed loft repeats
/// its first wire last.
///
/// # Errors
/// The kernel's `make_wire` errors.
pub(crate) fn prepared_wires(
    k: &dyn BrepKernel,
    prepared: &[Section],
    originals: &[Vec<Original>],
    closed: bool,
) -> KResult<(Vec<Shape>, Vec<LoftSection>)> {
    let mut wires = Vec::new();
    let mut sections = Vec::with_capacity(prepared.len() + usize::from(closed));
    let none = Vec::new();
    for (i, s) in prepared.iter().enumerate() {
        match s {
            Section::Point(pt) => sections.push(LoftSection::Point(*pt)),
            Section::Chain(chain) => {
                let orig = originals.get(i).unwrap_or(&none);
                let segs: Vec<CurveSeg> = chain
                    .iter()
                    .zip(900u64..)
                    .map(|(c, tag)| prepared_seg(c, orig, Tag(tag)))
                    .collect();
                sections.push(LoftSection::Wire(wires.len()));
                wires.push(k.make_wire(&segs, &Tolerance::DEFAULT)?.shape);
            }
        }
    }
    if closed {
        sections.push(LoftSection::Wire(0));
    }
    Ok((wires, sections))
}
