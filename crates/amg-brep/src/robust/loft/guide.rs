//! Rails and centerlines in the loft builder (KH-18; design note `kernel-robustness.md` §4,
//! nurbs note §6–7).
//!
//! **Rails.** Every rail must cross every section within [`RAIL_NET_TOL`]
//! ([`LoftError::RailMiss`] otherwise). The crossing points become user mapping points of
//! [`super::prepare`] (hard split points that matching honours), so after preparation every rail
//! runs through one matched vertex of every section ([`rail_columns`]). The own engine then
//! builds one patch per matched segment index, as the plain skin does ([`rail_patches`]):
//! - a patch with no rail on either side is the plain skin's patch;
//! - every other patch is a **Gordon surface** whose profiles are the sections' segments of
//!   that index and whose two guides are the bounding split lines: the rail where there is one,
//!   otherwise the plain skin's iso-curve through that vertex.
//!
//! Neighbouring patches share their bounding guide, so they meet within the Gordon
//! approximation (`fit_tol / 4` per curve) and sewing at `fit_tol` closes them.
//!
//! **Centerline.** [`centerline_curve`] joins the path's edges into one curve; the own engine
//! skins the prepared sections plus `per_gap` intermediate sections per gap placed with
//! rotation-minimising frames ([`amg_nurbs::frames::centerline_sections`]); the original
//! sections stay interpolated exactly.

use amg_core::{Point3, Tolerance};
use amg_nurbs::gordon::{GordonOpts, gordon};
use amg_nurbs::skin::Section;
use amg_nurbs::{NurbsCurve3, NurbsSurface3, Side, UV};

use super::{LoftError, MapPoint};
use crate::nurbs_conv::wire_to_chain;
use crate::shape::Shape;

/// A rail must cross every section within this distance, mm (the Gordon network tolerance,
/// `GordonOpts::default().net_tol`).
pub const RAIL_NET_TOL: f64 = 1e-4;

/// Samples of a rail for the coarse crossing search.
const RAIL_SAMPLES: usize = 256;
/// Samples per section segment for the coarse crossing search.
const SEG_SAMPLES: usize = 32;

/// The guide shape `s` (an edge or a wire) as one curve: its edges joined in wire order.
///
/// # Errors
/// [`LoftError::Guide`] with `index` when the shape is not an edge or wire, has a curve without
/// an exact NURBS form, or its edges do not meet.
pub(crate) fn guide_curve(s: &Shape, index: usize) -> Result<NurbsCurve3, LoftError> {
    let guide = |error| LoftError::Guide { index, error };
    let chain = wire_to_chain(s).map_err(guide)?;
    let mut it = chain.into_iter();
    let Some(mut c) = it.next() else {
        return Err(guide(crate::error::KernelError::InvalidInput {
            what: "guide",
            reason: "the guide has no edge".to_owned(),
            offending: Vec::new(),
        }));
    };
    let link = Tolerance {
        linear: 1e-6,
        angular: Tolerance::DEFAULT.angular,
    };
    for next in it {
        c = c.join(&next, &link).map_err(|e| {
            guide(crate::error::KernelError::InvalidInput {
                what: "guide",
                reason: e.to_string(),
                offending: Vec::new(),
            })
        })?;
    }
    Ok(c)
}

/// The centerline of a loft as one curve ([`guide_curve`] with index 0).
pub(crate) fn centerline_curve(s: &Shape) -> Result<NurbsCurve3, LoftError> {
    guide_curve(s, 0)
}

/// Where a rail crosses a section.
#[derive(Clone, Copy, Debug)]
struct Crossing {
    /// Parameter on the rail.
    t_rail: f64,
    /// Arc-length fraction on the section (`0` for a point section).
    fraction: f64,
    /// Distance between the rail and the section there, mm.
    distance: f64,
}

/// The rails, oriented from the first section to the last, and the mapping points that make
/// their crossings matched vertices.
#[derive(Clone, Debug)]
pub(crate) struct RailPlan {
    /// The rail curves, each running from the first section toward the last.
    pub rails: Vec<NurbsCurve3>,
    /// One mapping point per rail and gap between two chain sections.
    pub mapping: Vec<MapPoint>,
}

/// Reads the rails, checks that each crosses every section (`sections` as `prepare` reads
/// them, before preprocessing) within `net_tol`, and turns the crossings into mapping points.
///
/// # Errors
/// [`LoftError::Guide`] for an unreadable rail; [`LoftError::RailMiss`] with the rail and the
/// section it misses (the first miss, rail-major) and the closest distance found.
pub(crate) fn rail_plan(
    sections: &[Section],
    rails: &[Shape],
    net_tol: f64,
) -> Result<RailPlan, LoftError> {
    let mut curves = Vec::with_capacity(rails.len());
    let mut mapping = Vec::new();
    for (r, shape) in rails.iter().enumerate() {
        let mut rail = guide_curve(shape, r)?;
        let mut crossings = Vec::with_capacity(sections.len());
        for (i, s) in sections.iter().enumerate() {
            let c = crossing(&rail, s);
            if c.distance.is_nan() || c.distance > net_tol {
                return Err(LoftError::RailMiss {
                    rail: r,
                    section: i,
                    distance: c.distance,
                });
            }
            crossings.push(c);
        }
        // Run from the first section toward the last.
        if let (Some(a), Some(b)) = (crossings.first(), crossings.last())
            && a.t_rail > b.t_rail
        {
            rail = rail.reversed();
        }
        for g in 0..sections.len().saturating_sub(1) {
            if matches!(sections[g], Section::Chain(_))
                && matches!(sections[g + 1], Section::Chain(_))
            {
                mapping.push(MapPoint {
                    section: g,
                    s_this: crossings[g].fraction,
                    s_next: crossings[g + 1].fraction,
                });
            }
        }
        curves.push(rail);
    }
    Ok(RailPlan {
        rails: curves,
        mapping,
    })
}

/// The closest approach of `rail` and section `s`: a coarse search on samples, then alternating
/// projections (the curves cross, so this converges to the crossing).
fn crossing(rail: &NurbsCurve3, s: &Section) -> Crossing {
    let tol = Tolerance::DEFAULT;
    match s {
        Section::Point(p) => {
            let cp = rail.closest_point(*p, &tol);
            Crossing {
                t_rail: cp.t,
                fraction: 0.0,
                distance: cp.distance,
            }
        }
        Section::Chain(segs) => {
            let (r0, r1) = rail.domain();
            #[allow(clippy::cast_precision_loss, reason = "small counts")]
            let rail_pts: Vec<(f64, Point3)> = (0..=RAIL_SAMPLES)
                .map(|i| {
                    let t = r0 + (r1 - r0) * i as f64 / RAIL_SAMPLES as f64;
                    (t, rail.eval(t))
                })
                .collect();
            // Coarse: the closest pair of samples.
            let mut best = (f64::INFINITY, r0, 0usize, 0.0);
            for (k, seg) in segs.iter().enumerate() {
                let (a, b) = seg.domain();
                for j in 0..=SEG_SAMPLES {
                    #[allow(clippy::cast_precision_loss, reason = "small counts")]
                    let t = a + (b - a) * j as f64 / SEG_SAMPLES as f64;
                    let q = seg.eval(t);
                    for (tr, p) in &rail_pts {
                        let d = p.distance(q);
                        if d < best.0 {
                            best = (d, *tr, k, t);
                        }
                    }
                }
            }
            // Refine: rail point → closest section point → closest rail point → ...
            let (_, mut t_rail, mut k, mut t_seg) = best;
            let mut distance = f64::INFINITY;
            for _ in 0..64 {
                let p = rail.eval(t_rail);
                let mut on = (f64::INFINITY, k, t_seg);
                for (kk, seg) in segs.iter().enumerate() {
                    let cp = seg.closest_point(p, &tol);
                    if cp.distance < on.0 {
                        on = (cp.distance, kk, cp.t);
                    }
                }
                (k, t_seg) = (on.1, on.2);
                let q = segs[k].eval(t_seg);
                let cr = rail.closest_point(q, &tol);
                let moved = (cr.t - t_rail).abs();
                t_rail = cr.t;
                let done = cr.distance >= distance - 1e-15 || moved <= 1e-14 * (r1 - r0);
                distance = distance.min(cr.distance);
                if done {
                    break;
                }
            }
            // Arc-length fraction of the section point.
            let lens: Vec<f64> = segs.iter().map(|c| c.arc_length(None, 1e-13)).collect();
            let total: f64 = lens.iter().sum();
            let before: f64 = lens[..k].iter().sum();
            let (a, _) = segs[k].domain();
            let within = segs[k].arc_length(Some((a, t_seg)), 1e-13);
            let mut fraction = if total > 0.0 {
                (before + within) / total
            } else {
                0.0
            };
            let closed = match (segs.first(), segs.last()) {
                (Some(f), Some(l)) => f.start().distance(l.end()) <= 1e-6,
                _ => false,
            };
            if closed && fraction >= 1.0 - 1e-12 {
                fraction = 0.0;
            }
            Crossing {
                t_rail,
                fraction: fraction.clamp(0.0, 1.0),
                distance,
            }
        }
    }
}

/// The matched vertices of the prepared sections: per vertex index, the rail through it (if
/// any). Vertex `j` is the start of segment `j` (and, for open sections, `m` the end of the
/// last segment).
///
/// # Errors
/// A message when a rail does not run through one and the same matched vertex of every chain
/// section within `net_tol`, or two rails share a vertex.
pub(crate) fn rail_columns(
    prepared: &[Section],
    rails: &[NurbsCurve3],
    net_tol: f64,
) -> Result<Vec<Option<usize>>, String> {
    let chains: Vec<&Vec<NurbsCurve3>> = prepared
        .iter()
        .filter_map(|s| match s {
            Section::Chain(c) => Some(c),
            Section::Point(_) => None,
        })
        .collect();
    let Some(first) = chains.first() else {
        return Err("no chain section".to_owned());
    };
    let m = first.len();
    let closed = is_closed(first);
    let nv = if closed { m } else { m + 1 };
    let vertex = |c: &[NurbsCurve3], j: usize| {
        if j < c.len() {
            c[j].start()
        } else {
            c[c.len() - 1].end()
        }
    };
    let tol = Tolerance::DEFAULT;
    let mut columns = vec![None; nv];
    for (r, rail) in rails.iter().enumerate() {
        let mut column = None;
        for (i, c) in chains.iter().enumerate() {
            let (d, j) = (0..nv)
                .map(|j| (rail.closest_point(vertex(c, j), &tol).distance, j))
                .fold((f64::INFINITY, 0), |a, b| if b.0 < a.0 { b } else { a });
            if d > net_tol {
                return Err(format!(
                    "rail {r} runs through no matched vertex of chain section {i} ({d:.3e} mm)"
                ));
            }
            match column {
                None => column = Some(j),
                Some(c0) if c0 != j => {
                    return Err(format!(
                        "rail {r} runs through vertex {c0} and vertex {j} of different sections"
                    ));
                }
                Some(_) => {}
            }
        }
        let Some(j) = column else { continue };
        if columns[j].is_some() {
            return Err(format!("two rails run through matched vertex {j}"));
        }
        columns[j] = Some(r);
    }
    Ok(columns)
}

/// Closed sections with a single segment split at their arc-length middle, so every patch of
/// a railed loft is bounded by two different split lines (a rail alone cannot bound a patch).
pub(crate) fn split_single_segments(prepared: &[Section]) -> Vec<Section> {
    prepared
        .iter()
        .map(|s| match s {
            Section::Chain(c) if c.len() == 1 && is_closed(c) => {
                let len = c[0].arc_length(None, 1e-13);
                let t = c[0].param_at_length(0.5 * len, 1e-13 * len.max(1.0));
                match c[0].split(t) {
                    Ok((a, b)) => Section::Chain(vec![a, b]),
                    Err(_) => s.clone(),
                }
            }
            s => s.clone(),
        })
        .collect()
}

/// A Gordon surface for one patch: `(surface, largest network error)`, or why not.
pub(crate) type PatchGordon<'a> =
    dyn Fn(&[NurbsCurve3], &[NurbsCurve3]) -> Result<(NurbsSurface3, f64), String> + 'a;

/// The own Gordon (KH-15) of one patch, oriented as the skin's patches: u along the profiles
/// (first guide at `u = 0`), v across them (first profile at `v = 0`).
pub(crate) fn own_gordon(
    o: &GordonOpts,
) -> impl Fn(&[NurbsCurve3], &[NurbsCurve3]) -> Result<(NurbsSurface3, f64), String> + '_ {
    move |profiles, guides| {
        let g = gordon(profiles, guides, o).map_err(|e| e.to_string())?;
        let mut s = g.surface;
        if g.profile_params.first() > g.profile_params.last() {
            s = s.reversed(UV::V);
        }
        if g.guide_params.first() > g.guide_params.last() {
            s = s.reversed(UV::U);
        }
        Ok((s, g.max_network_error))
    }
}

/// `s` turned (reversed and/or transposed) so that `S(u0, v0)` is nearest `start` and
/// `S(u1, v0)` nearest `end` (an OCCT surface's directions are not known in advance).
pub(crate) fn orient_to(s: &NurbsSurface3, start: Point3, end: Point3) -> NurbsSurface3 {
    let mut best: Option<(f64, NurbsSurface3)> = None;
    for transpose in [false, true] {
        let base = if transpose { s.transposed() } else { s.clone() };
        for (ru, rv) in [(false, false), (true, false), (false, true), (true, true)] {
            let mut c = base.clone();
            if ru {
                c = c.reversed(UV::U);
            }
            if rv {
                c = c.reversed(UV::V);
            }
            let [(u0, u1), (v0, _)] = c.domain();
            let d = c.eval(u0, v0).distance(start) + c.eval(u1, v0).distance(end);
            if best.as_ref().is_none_or(|b| d < b.0) {
                best = Some((d, c));
            }
        }
    }
    best.map_or_else(|| s.clone(), |b| b.1)
}

/// The patches of a railed loft (module docs): the skin's patch for a column without a rail,
/// a Gordon patch through the column's segments and its two bounding guides otherwise.
/// Returns the patches and the largest Gordon network error (0 without Gordon patches).
///
/// `sections` are the sections the skin went through (no point sections), `skin` its patches
/// (one per segment index), `columns` the rail of each matched vertex.
///
/// # Errors
/// A message naming the patch whose Gordon surface failed.
pub(crate) fn rail_patches(
    sections: &[Section],
    skin: &[NurbsSurface3],
    rails: &[NurbsCurve3],
    columns: &[Option<usize>],
    patch_gordon: &PatchGordon<'_>,
) -> Result<(Vec<NurbsSurface3>, f64), String> {
    let chains: Vec<&Vec<NurbsCurve3>> = sections
        .iter()
        .map(|s| match s {
            Section::Chain(c) => Ok(c),
            Section::Point(_) => Err("rails with a point section are not supported".to_owned()),
        })
        .collect::<Result<_, _>>()?;
    let m = skin.len();
    let nv = columns.len();
    let mut out = Vec::with_capacity(m);
    let mut worst: f64 = 0.0;
    for (j, patch) in skin.iter().enumerate() {
        let (left, right) = (columns[j % nv], columns[(j + 1) % nv]);
        if left.is_none() && right.is_none() {
            out.push(patch.clone());
            continue;
        }
        let profiles: Vec<NurbsCurve3> = chains.iter().map(|c| c[j].clone()).collect();
        let guide = |rail: Option<usize>, side: Side| match rail {
            Some(r) => rails[r].clone(),
            None => patch.boundary(side),
        };
        let guides = [guide(left, Side::UMin), guide(right, Side::UMax)];
        let (s, err) =
            patch_gordon(&profiles, &guides).map_err(|e| format!("patch {j}: Gordon: {e}"))?;
        worst = worst.max(err);
        out.push(s);
    }
    Ok((out, worst))
}

fn is_closed(chain: &[NurbsCurve3]) -> bool {
    match (chain.first(), chain.last()) {
        (Some(a), Some(b)) => a.start().distance(b.end()) <= 1e-6,
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_nurbs::KnotVector;

    fn line(a: Point3, b: Point3) -> NurbsCurve3 {
        NurbsCurve3::new(
            1,
            KnotVector::new(vec![0.0, 0.0, 1.0, 1.0]).unwrap(),
            vec![a, b],
            None,
        )
        .unwrap()
    }

    #[test]
    fn a_rail_crossing_a_square_maps_to_its_fraction() {
        let p = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let square: Vec<NurbsCurve3> = (0..4).map(|i| line(p[i], p[(i + 1) % 4])).collect();
        // Crosses the second edge at its middle, at an angle.
        let rail = line(Point3::new(1.0, 1.0, -1.0), Point3::new(3.0, 1.0, 1.0));
        let c = crossing(&rail, &Section::Chain(square));
        assert!(c.distance < 1e-12, "{c:?}");
        assert!((c.fraction - 0.375).abs() < 1e-12, "{c:?}");
        assert!((c.t_rail - 0.5).abs() < 1e-12, "{c:?}");
    }
}
