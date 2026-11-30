//! [`loft_surfaces`]: one skin patch per matched segment index (nurbs note §5.1, §5.3).

#![allow(
    clippy::float_cmp,
    reason = "weights equal to exactly 1.0 select the non-rational path; bits are compared on purpose"
)]

use crate::basis::basis_funs;
use crate::fit::{self, EndDerivs, InterpOpts, LsqOpts};
use crate::knots::find_span;
use crate::{
    Grid, KnotVector, MAX_DEGREE, NurbsCurve3, NurbsError, NurbsSurface, NurbsSurface3, Point2,
    Point3, Tolerance, Vec3,
};

use super::compat::compatible_with;
use super::{CompatMethod, Compatible, EndCondition, LoftSurfaces, Section, SkinOpts, VParams};

/// Largest gap between consecutive segments of a chain that still counts as a shared vertex
/// (and between the ends of a chain that still counts as closed), mm.
const GAP_TOL: f64 = Tolerance::DEFAULT.linear;
/// Section tangents closer than this (rad) make a vertex G1 (tangent-merged chains).
const G1_DETECT: f64 = 1e-6;
/// Exact-path tangents must be parallel to this (rad) to keep patches G1 without repair.
const G1_EXACT: f64 = 1e-12;
/// Relative spread of the left/right speed ratios accepted on the exact path.
const RATIO_TOL: f64 = 1e-10;
/// Interior samples per knot span for the cross-boundary field fit (plus the Greville points).
const FIELD_SAMPLES: usize = 4;
/// u samples per patch for `max_section_error`.
const ERR_SAMPLES: usize = 16;

/// Skins matched sections (nurbs note §5): one patch per segment index `k`, built from the
/// `k`-th segments of all curve sections made compatible by [`super::make_compatible`].
///
/// - **v-parameters:** one set for the whole loft ([`VParams`]; the averages run over every
///   control-point column of every patch, apex sections repeat their point). The v-knots
///   are the averaging knots (eq. 9.8) of the parameters, extended by the end constraints, and
///   every column of every patch is interpolated with the same parameters, knots and degree
///   (A9.1; closed lofts: periodic interpolation, clamped at the first section).
/// - **Shared columns:** the column at each section vertex (between patch `k − 1` and `k`, and
///   the seam of closed chains) is interpolated once, together with its end-derivative rows,
///   and copied into both patches, so neighbouring patch boundaries are bit-identical. A
///   vertex where every section is G1 (tangent-merged chains) keeps the patches G1: if the
///   exact compatible curves would break it (different left/right speed ratios per section,
///   or non-uniform rational weights) the adjacent patches are re-approximated with end
///   tangents of one common ratio ([`CompatMethod::Approximated`]).
/// - **Rational sections** are skinned in homogeneous space; each section's segment weights
///   are scaled (shape unchanged) so neighbouring segments agree at their shared vertex.
/// - **End conditions** ([`EndCondition`], note §5.3) become first (and for `Smooth` second)
///   derivative rows of every column. Field targets are sampled at the section's Greville
///   abscissae plus 4 points per span and fitted by least squares in the section's u-basis;
///   the vertex values are computed once and shared. `Smooth` sets the normal part of
///   `S_vv` to `κ_n |S_v|²` and keeps the tangential part of the natural (G1-only) skin.
/// - **Degree in v:** `degree_v`, reduced to `n_sections − 1 + constraints` (open) or
///   `n_sections − 1` (closed); `ruled` forces 1. Two sections without end conditions give a
///   ruled surface.
///
/// Errors: `Degree` for `degree_v` outside `1..=MAX_DEGREE`; `Incompatible` for chains with
/// different segment counts, point sections in the middle, or segments that do not meet
/// (gap > 1e-6 mm); `Degenerate` for fewer than two sections, no curve section, coinciding
/// consecutive sections, invalid explicit parameters, end conditions that do not fit the
/// section kind, `closed` or `ruled` combined with end conditions, a degree too low for the
/// end conditions, an undefined field value or non-positive rational skin weights; plus the
/// errors of [`super::make_compatible`]. If homogeneous interpolation of rational sections
/// gives non-positive skin weights, the loft is rebuilt from non-rational approximations of
/// all sections ([`CompatMethod::Approximated`]).
pub fn loft_surfaces(sections: &[Section], o: &SkinOpts<'_>) -> Result<LoftSurfaces, NurbsError> {
    let plan = Plan::new(sections, o)?;
    match plan.run(false) {
        // Homogeneous interpolation of strongly varying weights can leave the positive
        // range: fall back to non-rational (approximated) sections.
        Err(NurbsError::Degenerate(msg)) if msg == NEG_WEIGHTS => plan.run(true),
        r => r,
    }
}

/// Error message of a rational skin whose interpolated weights are not positive.
const NEG_WEIGHTS: &str = "rational skin weights are not positive";

/// Number of derivative rows an end condition adds.
fn n_cons(c: &EndCondition<'_>) -> usize {
    match c {
        EndCondition::Free => 0,
        EndCondition::Smooth { .. } => 2,
        _ => 1,
    }
}

/// Validated loft inputs.
struct Plan<'s, 'o> {
    sections: &'s [Section],
    o: &'o SkinOpts<'o>,
    /// Indices of the curve sections in `sections`.
    chain_ix: Vec<usize>,
    /// Segment count.
    kseg: usize,
    /// Degree in v.
    q: usize,
}

impl<'s, 'o> Plan<'s, 'o> {
    fn new(sections: &'s [Section], o: &'o SkinOpts<'o>) -> Result<Self, NurbsError> {
        let ns = sections.len();
        if ns < 2 {
            return Err(NurbsError::Degenerate("a loft needs at least two sections"));
        }
        if o.degree_v == 0 || o.degree_v > MAX_DEGREE {
            return Err(NurbsError::Degree(o.degree_v));
        }
        let mut chain_ix = Vec::with_capacity(ns);
        let mut kseg = 0;
        for (j, s) in sections.iter().enumerate() {
            match s {
                Section::Point(p) => {
                    if j != 0 && j != ns - 1 {
                        return Err(NurbsError::Incompatible(format!(
                            "section {j}: point sections are allowed only first or last"
                        )));
                    }
                    if !p.is_finite() {
                        return Err(NurbsError::Degenerate("point section is not finite"));
                    }
                }
                Section::Chain(c) => {
                    if c.is_empty() {
                        return Err(NurbsError::Incompatible(format!(
                            "section {j} has no segments"
                        )));
                    }
                    if chain_ix.is_empty() {
                        kseg = c.len();
                    } else if c.len() != kseg {
                        return Err(NurbsError::Incompatible(format!(
                            "section {j} has {} segments, section {} has {kseg}",
                            c.len(),
                            chain_ix[0]
                        )));
                    }
                    chain_ix.push(j);
                }
            }
        }
        if chain_ix.is_empty() {
            return Err(NurbsError::Degenerate("a loft needs a curve section"));
        }
        let is_point = |j: usize| matches!(sections[j], Section::Point(_));
        for (c, j) in [(&o.start, 0), (&o.end, ns - 1)] {
            let weight = match *c {
                EndCondition::Free => None,
                EndCondition::Direction { weight, .. } => Some(weight),
                EndCondition::Tangent { weight, .. } | EndCondition::Smooth { weight, .. } => {
                    if is_point(j) {
                        return Err(NurbsError::Degenerate(
                            "tangent and smooth end conditions need a curve section",
                        ));
                    }
                    Some(weight)
                }
                EndCondition::PointTangent { weight, .. } => {
                    if !is_point(j) {
                        return Err(NurbsError::Degenerate(
                            "the point-tangent end condition applies to point sections only",
                        ));
                    }
                    Some(weight)
                }
            };
            if weight.is_some_and(|w| !(w.is_finite() && w > 0.0)) {
                return Err(NurbsError::Degenerate(
                    "end-condition weights must be positive",
                ));
            }
        }
        let (s, e) = (n_cons(&o.start), n_cons(&o.end));
        if o.closed && (s + e > 0 || is_point(0) || is_point(ns - 1)) {
            return Err(NurbsError::Degenerate(
                "a closed loft takes neither end conditions nor point sections",
            ));
        }
        if o.ruled && s + e > 0 {
            return Err(NurbsError::Degenerate(
                "a ruled loft takes no end conditions",
            ));
        }
        let q = if o.ruled {
            1
        } else if o.closed {
            o.degree_v.min(ns - 1)
        } else {
            o.degree_v.min(ns - 1 + s + e)
        };
        if (s > 0 && q < s + 1) || (e > 0 && q < e + 1) {
            return Err(NurbsError::Degenerate(
                "degree_v is too low for the end conditions",
            ));
        }
        Ok(Plan {
            sections,
            o,
            chain_ix,
            kseg,
            q,
        })
    }

    fn chain(&self, jj: usize) -> &'s [NurbsCurve3] {
        match &self.sections[self.chain_ix[jj]] {
            Section::Chain(c) => c,
            Section::Point(_) => &[],
        }
    }

    fn run(&self, all_approx: bool) -> Result<LoftSurfaces, NurbsError> {
        let ns = self.sections.len();
        let nc = self.chain_ix.len();
        let kseg = self.kseg;
        // ---- 1. compatibility per segment index -------------------------------------------
        let seg_curves = |k: usize| -> Vec<NurbsCurve3> {
            (0..nc).map(|jj| self.chain(jj)[k].clone()).collect()
        };
        let mut comp: Vec<Compatible<Point3>> = Vec::with_capacity(kseg);
        for k in 0..kseg {
            comp.push(compatible_with(&seg_curves(k), self.o.compat, None, false)?);
        }
        // ---- 2. vertices: gaps, seam, G1 --------------------------------------------------
        let mut seam = true;
        for jj in 0..nc {
            let ch = self.chain(jj);
            for k in 1..kseg {
                let g = (ch[k - 1].end() - ch[k].start()).length();
                if g.is_nan() || g > GAP_TOL {
                    return Err(NurbsError::Incompatible(format!(
                        "section {}: segments {} and {k} do not meet (gap {g:e} mm)",
                        self.chain_ix[jj],
                        k - 1
                    )));
                }
            }
            let g = (ch[kseg - 1].end() - ch[0].start()).length();
            seam &= g <= GAP_TOL;
        }
        let topo = Topo { kseg, seam };
        let g1: Vec<bool> = (0..topo.n_vert())
            .map(|v| match topo.sides(v) {
                (Some(l), Some(r)) => (0..nc).all(|jj| {
                    let (tl, tr) = (
                        end_d1(&comp[l].curves[jj], true),
                        end_d1(&comp[r].curves[jj], false),
                    );
                    angle(tl, tr).is_some_and(|a| a <= G1_DETECT)
                }),
                _ => false,
            })
            .collect();
        self.repair_g1(&mut comp, &topo, &g1, all_approx)?;
        // ---- 3. weights: scale each segment so neighbours agree at the vertex -------------
        let mut scale = vec![vec![1.0f64; kseg]; nc];
        for (jj, sc) in scale.iter_mut().enumerate() {
            let mut prev_end = 1.0;
            for k in 0..kseg {
                let c = &comp[k].curves[jj];
                let (s0, e0) = c.weights().map_or((1.0, 1.0), |w| (w[0], w[w.len() - 1]));
                sc[k] = if k == 0 { 1.0 / s0 } else { prev_end / s0 };
                prev_end = sc[k] * e0;
            }
            // One constant per section keeps the vertices consistent; choose it so the
            // section's weights have geometric mean 1 (weights then vary little across
            // sections, which keeps the interpolated skin weights positive).
            let (mut log_sum, mut count) = (0.0, 0usize);
            for (k, &f) in sc.iter().enumerate() {
                if let Some(w) = comp[k].curves[jj].weights() {
                    log_sum += w.iter().map(|x| (x * f).ln()).sum::<f64>();
                    count += w.len();
                } else if f != 1.0 {
                    log_sum += f.ln() * comp[k].curves[jj].poles().len() as f64;
                    count += comp[k].curves[jj].poles().len();
                }
            }
            if count > 0 && log_sum != 0.0 {
                let g = (-log_sum / count as f64).exp();
                for f in sc.iter_mut() {
                    *f *= g;
                }
            }
        }
        let topo = if topo.seam {
            let loop_ok = (0..nc).all(|jj| {
                let c = &comp[kseg - 1].curves[jj];
                let e0 = c.weights().map_or(1.0, |w| w[w.len() - 1]);
                let s0 = comp[0].curves[jj].weights().map_or(1.0, |w| w[0]);
                let (a, b) = (scale[jj][kseg - 1] * e0, scale[jj][0] * s0);
                (a - b).abs() <= 1e-14 * a.abs().max(b.abs())
            });
            Topo {
                kseg,
                seam: loop_ok,
            }
        } else {
            topo
        };
        // Scaled section curves per patch (same shape) and their homogeneous columns.
        let sec: Vec<Vec<NurbsCurve3>> = (0..kseg)
            .map(|k| {
                (0..nc)
                    .map(|jj| scaled(&comp[k].curves[jj], scale[jj][k]))
                    .collect()
            })
            .collect();
        // ---- 4. column data --------------------------------------------------------------
        let cols = Columns::new(self, &sec, &topo);
        // ---- 5. v-parameters -------------------------------------------------------------
        let v = self.v_params(&cols)?;
        // ---- 6. end-derivative rows ------------------------------------------------------
        let ctx = VCtx {
            q: self.q,
            v: &v,
            closed: self.o.closed,
        };
        let mut rows = Rows::empty(&cols);
        for at_end in [false, true] {
            let cond = if at_end { &self.o.end } else { &self.o.start };
            if n_cons(cond) > 0 {
                self.d1_rows(&cols, &sec, &topo, &v, at_end, &mut rows)?;
            }
        }
        if matches!(self.o.start, EndCondition::Smooth { .. })
            || matches!(self.o.end, EndCondition::Smooth { .. })
        {
            let pass1 = build(&cols, &rows, &sec, &ctx)?;
            for at_end in [false, true] {
                let cond = if at_end { &self.o.end } else { &self.o.start };
                if let EndCondition::Smooth { field, .. } = cond {
                    self.d2_rows(*field, &cols, &sec, &topo, &v, at_end, &pass1, &mut rows)?;
                }
            }
        }
        // ---- 7. interpolate and assemble -------------------------------------------------
        let patches = build(&cols, &rows, &sec, &ctx)?.patches;
        // ---- 8. section error ------------------------------------------------------------
        let mut max_err = 0.0f64;
        let mut methods = Vec::with_capacity(kseg);
        for (k, s) in patches.iter().enumerate() {
            if let CompatMethod::Approximated { max_error } = comp[k].method {
                max_err = max_err.max(max_error);
            }
            methods.push(comp[k].method);
            for (j, &vj) in v.iter().take(ns).enumerate() {
                for t in 0..=ERR_SAMPLES {
                    let u = t as f64 / ERR_SAMPLES as f64;
                    let want = match &self.sections[j] {
                        Section::Point(a) => *a,
                        Section::Chain(_) => {
                            let jj = self.chain_ix.binary_search(&j).unwrap_or(0);
                            sec[k][jj].eval(u)
                        }
                    };
                    max_err = max_err.max((s.eval(u, vj) - want).length());
                }
            }
        }
        Ok(LoftSurfaces {
            patches,
            v_params: v,
            compat: methods,
            max_section_error: max_err,
        })
    }

    /// Keeps G1 vertices G1 (see [`loft_surfaces`]): marks patches whose exact curves cannot
    /// stay G1 and re-approximates every approximated patch next to a G1 vertex with end
    /// tangents of one left/right ratio per vertex.
    fn repair_g1(
        &self,
        comp: &mut [Compatible<Point3>],
        topo: &Topo,
        g1: &[bool],
        all_approx: bool,
    ) -> Result<(), NurbsError> {
        let kseg = self.kseg;
        let nc = self.chain_ix.len();
        let mut approx: Vec<bool> = comp
            .iter()
            .map(|c| all_approx || matches!(c.method, CompatMethod::Approximated { .. }))
            .collect();
        let uniform: Vec<bool> = comp.iter().map(|c| uniform_weights(&c.curves)).collect();
        for (v, _) in g1.iter().enumerate().filter(|(_, g)| **g) {
            let (Some(l), Some(r)) = topo.sides(v) else {
                continue;
            };
            for side in [l, r] {
                if !approx[side] && !uniform[side] {
                    approx[side] = true;
                }
            }
            if !approx[l] && !approx[r] {
                let ok = (0..nc).all(|jj| {
                    let tl = end_d1(&comp[l].curves[jj], true);
                    let tr = end_d1(&comp[r].curves[jj], false);
                    angle(tl, tr).is_some_and(|a| a <= G1_EXACT)
                }) && {
                    let r: Vec<f64> = (0..nc)
                        .map(|jj| {
                            end_d1(&comp[l].curves[jj], true).length()
                                / end_d1(&comp[r].curves[jj], false).length()
                        })
                        .collect();
                    let (lo, hi) = r
                        .iter()
                        .fold((f64::INFINITY, 0.0f64), |(a, b), &x| (a.min(x), b.max(x)));
                    hi <= lo * (1.0 + RATIO_TOL)
                };
                if !ok {
                    approx[l] = true;
                    approx[r] = true;
                }
            }
        }
        // Targets: (left patch end, right patch start) derivative per chain section.
        let mut start_t: Vec<Option<Vec<Vec3>>> = vec![None; kseg];
        let mut end_t: Vec<Option<Vec<Vec3>>> = vec![None; kseg];
        for (v, _) in g1.iter().enumerate().filter(|(_, g)| **g) {
            let (Some(l), Some(r)) = topo.sides(v) else {
                continue;
            };
            if !approx[l] && !approx[r] {
                continue;
            }
            let src = |k: usize, jj: usize, at_end: bool| -> Vec3 {
                let c = self.chain(jj)[k].reparametrized((0.0, 1.0));
                end_d1(&c, at_end)
            };
            let dl: Vec<Vec3> = (0..nc)
                .map(|jj| {
                    if approx[l] {
                        src(l, jj, true)
                    } else {
                        end_d1(&comp[l].curves[jj], true)
                    }
                })
                .collect();
            let dr: Vec<Vec3> = (0..nc)
                .map(|jj| {
                    if approx[r] {
                        src(r, jj, false)
                    } else {
                        end_d1(&comp[r].curves[jj], false)
                    }
                })
                .collect();
            let ratio: Vec<f64> = dl
                .iter()
                .zip(&dr)
                .map(|(a, b)| a.length() / b.length())
                .collect();
            if ratio.iter().any(|r| !(r.is_finite() && *r > 0.0)) {
                continue;
            }
            let big_r = (ratio.iter().map(|r| r.ln()).sum::<f64>() / nc as f64).exp();
            let mut lt = Vec::with_capacity(nc);
            let mut rt = Vec::with_capacity(nc);
            for jj in 0..nc {
                let (a, b, rj) = (dl[jj].length(), dr[jj].length(), ratio[jj]);
                let (dir, am, bm) = match (approx[l], approx[r]) {
                    (true, true) => (
                        (dl[jj] / a + dr[jj] / b).normalize_or_zero(),
                        a * (big_r / rj).sqrt(),
                        b * (rj / big_r).sqrt(),
                    ),
                    (false, _) => (dl[jj] / a, a, a / big_r),
                    (_, false) => (dr[jj] / b, big_r * b, b),
                };
                lt.push(dir * am);
                rt.push(dir * bm);
            }
            if approx[l] {
                end_t[l] = Some(lt);
            }
            if approx[r] {
                start_t[r] = Some(rt);
            }
        }
        for k in 0..kseg {
            let forced = approx[k] && !matches!(comp[k].method, CompatMethod::Approximated { .. });
            if !(forced || start_t[k].is_some() || end_t[k].is_some()) {
                continue;
            }
            let ends: Vec<EndDerivs<Point3>> = (0..nc)
                .map(|jj| EndDerivs {
                    start: start_t[k].as_ref().map(|t| t[jj]),
                    end: end_t[k].as_ref().map(|t| t[jj]),
                    ..EndDerivs::default()
                })
                .collect();
            let curves: Vec<NurbsCurve3> = (0..nc).map(|jj| self.chain(jj)[k].clone()).collect();
            comp[k] = compatible_with(&curves, self.o.compat, Some(&ends), true)?;
        }
        Ok(())
    }

    /// v-parameter per section (plus the closing one when closed).
    fn v_params(&self, cols: &Columns) -> Result<Vec<f64>, NurbsError> {
        let ns = self.sections.len();
        let closed = self.o.closed;
        let nv = if closed { ns + 1 } else { ns };
        let v = match self.o.v_params {
            VParams::Explicit(v) => {
                if v.len() != nv || v.iter().any(|x| !x.is_finite()) || !fit::strictly_increasing(v)
                {
                    return Err(NurbsError::Degenerate(
                        "explicit v-parameters must be finite and strictly increasing, one per section (plus the closing one)",
                    ));
                }
                v.clone()
            }
            VParams::Uniform => (0..nv).map(|j| j as f64 / (nv - 1) as f64).collect(),
            VParams::Centripetal | VParams::ChordLength => {
                let centripetal = matches!(self.o.v_params, VParams::Centripetal);
                let mut acc = vec![0.0; nv];
                let mut used = 0usize;
                let mut d = vec![0.0; nv];
                for c in cols.all() {
                    let mut total = 0.0;
                    for (j, dj) in d.iter_mut().enumerate().skip(1) {
                        let a = c.pts[j - 1];
                        let b = c.pts[j % ns];
                        let l = (b - a).length();
                        *dj = if centripetal { l.sqrt() } else { l };
                        total += *dj;
                    }
                    if !(total > 0.0 && total.is_finite()) {
                        continue;
                    }
                    used += 1;
                    let mut s = 0.0;
                    for j in 1..nv {
                        s += d[j];
                        acc[j] += s / total;
                    }
                }
                if used == 0 {
                    return Err(NurbsError::Degenerate("all sections coincide"));
                }
                let inv = 1.0 / used as f64;
                let mut v: Vec<f64> = acc.iter().map(|x| x * inv).collect();
                v[nv - 1] = 1.0;
                if !fit::strictly_increasing(&v) {
                    return Err(NurbsError::Degenerate("two consecutive sections coincide"));
                }
                v
            }
        };
        Ok(v)
    }

    /// Magnitude `weight · L / Δv` at one end.
    fn magnitude(&self, cols: &Columns, v: &[f64], at_end: bool, weight: f64) -> f64 {
        let ns = self.sections.len();
        let (a, b) = if at_end { (ns - 1, ns - 2) } else { (0, 1) };
        let mut sum = 0.0;
        let mut n = 0usize;
        for c in cols.all() {
            sum += (c.pts[b] - c.pts[a]).length();
            n += 1;
        }
        let l = sum / n.max(1) as f64;
        let dv = if at_end {
            v[ns - 1] - v[ns - 2]
        } else {
            v[1] - v[0]
        };
        weight * l / dv
    }

    /// First-derivative rows at one end.
    fn d1_rows(
        &self,
        cols: &Columns,
        sec: &[Vec<NurbsCurve3>],
        topo: &Topo,
        v: &[f64],
        at_end: bool,
        rows: &mut Rows,
    ) -> Result<(), NurbsError> {
        let ns = self.sections.len();
        let (j_end, j_next) = if at_end { (ns - 1, ns - 2) } else { (0, 1) };
        let sgn = if at_end { -1.0 } else { 1.0 };
        let cond = if at_end { self.o.end } else { self.o.start };
        let dv = if at_end {
            v[ns - 1] - v[ns - 2]
        } else {
            v[1] - v[0]
        };
        let put = |rows: &mut Rows, id: ColId, d: Vec3| rows.set(id, at_end, 1, d);
        match cond {
            EndCondition::Free => {}
            EndCondition::Direction { dir, weight } => {
                let t = dir.get() * (sgn * self.magnitude(cols, v, at_end, weight));
                for (id, c) in cols.ids() {
                    put(rows, id, t * c.w[j_end]);
                }
            }
            EndCondition::PointTangent { normal, weight } => {
                let n = normal.get();
                let f = sgn * weight / dv;
                for (id, c) in cols.ids() {
                    let chord = c.pts[j_next] - c.pts[j_end];
                    let proj = chord - n * chord.dot(n);
                    put(rows, id, proj * (f * c.w[j_end]));
                }
            }
            EndCondition::Tangent { field, weight } | EndCondition::Smooth { field, weight } => {
                let m = sgn * self.magnitude(cols, v, at_end, weight);
                let jj = self.chain_ix.binary_search(&j_end).unwrap_or(0);
                // Vertex values once per vertex.
                let mut vert = Vec::with_capacity(topo.n_vert());
                for vx in 0..topo.n_vert() {
                    let c = cols.vertex(vx);
                    let du = vertex_tangent(sec, topo, vx, jj);
                    let dir = field
                        .direction(c.pts[j_end], du)
                        .ok_or(NurbsError::Degenerate(
                            "cross-boundary field undefined at a section vertex",
                        ))?;
                    let d = dir.get() * m;
                    vert.push(d * c.w[j_end]);
                    put(rows, ColId::Vertex(vx), d * c.w[j_end]);
                }
                for (k, sk) in sec.iter().enumerate() {
                    let c = &sk[jj];
                    let (vl, vr) = (topo.left_vertex(k), topo.right_vertex(k));
                    let d = fit_field(c, vert[vl], vert[vr], |_u, p, du| {
                        let dir = field.direction(p, du).ok_or(NurbsError::Degenerate(
                            "cross-boundary field undefined on a section",
                        ))?;
                        Ok(dir.get() * m)
                    })?;
                    for (i, di) in d.iter().enumerate().take(d.len() - 1).skip(1) {
                        put(rows, ColId::Inner(k, i), *di);
                    }
                }
            }
        }
        Ok(())
    }

    /// Second-derivative rows (`Smooth`) from the natural G1 skin `pass1`.
    #[allow(clippy::too_many_arguments, reason = "internal step of one algorithm")]
    fn d2_rows(
        &self,
        field: &dyn super::CrossBoundaryField,
        cols: &Columns,
        sec: &[Vec<NurbsCurve3>],
        topo: &Topo,
        v: &[f64],
        at_end: bool,
        pass1: &Built,
        rows: &mut Rows,
    ) -> Result<(), NurbsError> {
        let ns = self.sections.len();
        let j_end = if at_end { ns - 1 } else { 0 };
        let jj = self.chain_ix.binary_search(&j_end).unwrap_or(0);
        let ve = v[j_end];
        let undefined = || NurbsError::Degenerate("cross-boundary field has no normal curvature");
        // Target S_vv from the natural second derivative `s2`, the first derivative `s1`
        // (Cartesian) and the field at `p`.
        // Normal part `κ_n |S_v|² n`; tangential part = the natural acceleration along the
        // cross-boundary direction (its component along the section is dropped, which keeps
        // the target exactly representable on analytic planes and cylinders).
        let target = |p: Point3, s1: Vec3, s2: Vec3| -> Result<Vec3, NurbsError> {
            let m2 = s1.length_squared();
            let dir = crate::Dir3::new(s1, &Tolerance::DEFAULT).ok_or_else(undefined)?;
            let (kappa, n) = field.normal_curvature(p, dir).ok_or_else(undefined)?;
            let (n, d) = (n.get(), dir.get());
            let d = (d - n * d.dot(n)).normalize_or_zero();
            Ok(d * s2.dot(d) + n * (kappa * m2))
        };
        let mut vert = Vec::with_capacity(topo.n_vert());
        for vx in 0..topo.n_vert() {
            let c = cols.vertex(vx);
            let col = &pass1.vertex[vx];
            let d = col.derivs(ve, 2);
            let t = target(c.pts[j_end], d[1], d[2])?;
            let h = t * c.w[j_end];
            vert.push(h);
            rows.set(ColId::Vertex(vx), at_end, 2, h);
        }
        for (k, sk) in sec.iter().enumerate() {
            let c = &sk[jj];
            let s = &pass1.patches[k];
            let (vl, vr) = (topo.left_vertex(k), topo.right_vertex(k));
            let d = fit_field(c, vert[vl], vert[vr], |u, p, _du| {
                let sd = s.derivs(u, ve, 2);
                target(p, sd.d[0][1], sd.d[0][2])
            })?;
            for (i, di) in d.iter().enumerate().take(d.len() - 1).skip(1) {
                rows.set(ColId::Inner(k, i), at_end, 2, *di);
            }
        }
        Ok(())
    }
}

/// Patch / vertex topology of the section chains.
#[derive(Clone, Copy, Debug)]
struct Topo {
    kseg: usize,
    /// Chains are closed and the seam column is shared by the last and first patch.
    seam: bool,
}

impl Topo {
    fn n_vert(&self) -> usize {
        if self.seam { self.kseg } else { self.kseg + 1 }
    }
    fn left_vertex(&self, k: usize) -> usize {
        k
    }
    fn right_vertex(&self, k: usize) -> usize {
        if self.seam && k + 1 == self.kseg {
            0
        } else {
            k + 1
        }
    }
    /// (patch ending at the vertex, patch starting at it).
    fn sides(&self, v: usize) -> (Option<usize>, Option<usize>) {
        let left = if v > 0 {
            Some(v - 1)
        } else if self.seam {
            Some(self.kseg - 1)
        } else {
            None
        };
        let right = (v < self.kseg).then_some(v);
        (left, right)
    }
}

/// First derivative of `c` at its start or end.
fn end_d1(c: &NurbsCurve3, at_end: bool) -> Vec3 {
    let (a, b) = c.domain();
    c.derivs(if at_end { b } else { a }, 1)[1]
}

/// Angle between two vectors; `None` if one is zero or not finite.
fn angle(a: Vec3, b: Vec3) -> Option<f64> {
    let (la, lb) = (a.length(), b.length());
    if !(la > 0.0 && lb > 0.0 && la.is_finite() && lb.is_finite()) {
        return None;
    }
    let c = a.cross(b).length();
    Some(c.atan2(a.dot(b)))
}

/// True if the weights of compatible curves are `c_j · ŵ_i` (one weight pattern per patch).
fn uniform_weights(curves: &[NurbsCurve3]) -> bool {
    let Some(w0) = curves[0].weights() else {
        return curves
            .iter()
            .all(|c| c.weights().is_none() || !c.is_rational());
    };
    curves.iter().all(|c| match c.weights() {
        None => !curves[0].is_rational(),
        Some(w) => w.iter().zip(w0).all(|(&a, &b)| {
            let x = a * w0[0];
            let y = b * w[0];
            (x - y).abs() <= 1e-12 * x.abs().max(y.abs())
        }),
    })
}

/// `c` with every weight multiplied by `s` (same shape); non-rational stays non-rational
/// when `s == 1`.
fn scaled(c: &NurbsCurve3, s: f64) -> NurbsCurve3 {
    if s == 1.0 {
        return c.clone();
    }
    let w: Vec<f64> = match c.weights() {
        Some(w) => w.iter().map(|x| x * s).collect(),
        None => vec![s; c.poles().len()],
    };
    NurbsCurve3::new_unchecked(c.degree(), c.knots().clone(), c.poles().to_vec(), Some(w))
}

/// Weight function `W(u)` of `c` (1 for non-rational curves).
fn weight_at(c: &NurbsCurve3, u: f64) -> f64 {
    let Some(w) = c.weights() else {
        return 1.0;
    };
    let p = c.degree();
    let k = c.knots().as_slice();
    let n = c.poles().len();
    let span = find_span(k, p, n, u);
    let mut nb = [0.0; MAX_DEGREE + 1];
    basis_funs(k, span, u, p, &mut nb);
    (0..=p).map(|r| nb[r] * w[span - p + r]).sum()
}

/// Unit section tangent at vertex `vx` of chain `jj` (average of both sides).
fn vertex_tangent(sec: &[Vec<NurbsCurve3>], topo: &Topo, vx: usize, jj: usize) -> Vec3 {
    let (l, r) = topo.sides(vx);
    let tl = l.map(|k| end_d1(&sec[k][jj], true).normalize_or_zero());
    let tr = r.map(|k| end_d1(&sec[k][jj], false).normalize_or_zero());
    match (tl, tr) {
        (Some(a), Some(b)) => {
            let s = a + b;
            if s.length() > 1e-9 { s.normalize() } else { b }
        }
        (Some(a), None) => a,
        (None, Some(b)) => b,
        (None, None) => Vec3::ZERO,
    }
}

/// Least-squares fit (fixed ends) in the u-basis of `c` of `W(u) · target(u)`; returns one
/// homogeneous coefficient per pole, the ends replaced by the shared vertex values.
fn fit_field(
    c: &NurbsCurve3,
    first: Vec3,
    last: Vec3,
    target: impl Fn(f64, Point3, Vec3) -> Result<Vec3, NurbsError>,
) -> Result<Vec<Vec3>, NurbsError> {
    let p = c.degree();
    let kv = c.knots();
    let ks = kv.as_slice();
    let mut us = kv.greville(p);
    for w in ks.windows(2) {
        if w[0] < w[1] {
            for i in 1..=FIELD_SAMPLES {
                us.push(w[0] + (w[1] - w[0]) * (i as f64 / (FIELD_SAMPLES + 1) as f64));
            }
        }
    }
    us.sort_by(f64::total_cmp);
    us.dedup();
    let n = us.len();
    let mut data = Vec::with_capacity(n);
    for (i, &u) in us.iter().enumerate() {
        if i == 0 {
            data.push(first);
        } else if i + 1 == n {
            data.push(last);
        } else {
            let d = c.derivs(u, 1);
            data.push(target(u, d[0], d[1])? * weight_at(c, u));
        }
    }
    let f = fit::approximate_lsq(
        &data,
        &LsqOpts {
            degree: p,
            knots: kv.clone(),
            params: us,
            fix_ends: true,
            ends: EndDerivs::default(),
            data_weights: None,
        },
    )?;
    let mut d = f.curve.poles().to_vec();
    let m = d.len();
    d[0] = first;
    d[m - 1] = last;
    Ok(d)
}

/// One control-point column across the sections: Cartesian points and weights.
#[derive(Clone, Debug)]
struct ColData {
    pts: Vec<Point3>,
    w: Vec<f64>,
}

/// Column identity: a shared vertex column or an inner column `(patch, pole)`.
#[derive(Clone, Copy, Debug)]
enum ColId {
    Vertex(usize),
    Inner(usize, usize),
}

/// All columns of the loft.
struct Columns {
    vertex: Vec<ColData>,
    /// `inner[k][i]` for `i = 1 .. n_k − 1` (index 0 and n_k − 1 unused).
    inner: Vec<Vec<ColData>>,
    /// Pole count per patch.
    n_u: Vec<usize>,
    topo: Topo,
}

impl Columns {
    fn new(plan: &Plan<'_, '_>, sec: &[Vec<NurbsCurve3>], topo: &Topo) -> Columns {
        let ns = plan.sections.len();
        let kseg = plan.kseg;
        let nc = plan.chain_ix.len();
        // Chain index of the section next to an apex.
        let neighbour = |j: usize| -> usize { if j == 0 { 0 } else { nc - 1 } };
        let col = |get: &dyn Fn(usize) -> (Point3, f64)| -> ColData {
            let mut pts = Vec::with_capacity(ns);
            let mut w = Vec::with_capacity(ns);
            let mut jj = 0;
            for (j, s) in plan.sections.iter().enumerate() {
                match s {
                    Section::Chain(_) => {
                        let (p, wt) = get(jj);
                        pts.push(p);
                        w.push(wt);
                        jj += 1;
                    }
                    Section::Point(a) => {
                        pts.push(*a);
                        w.push(get(neighbour(j)).1);
                    }
                }
            }
            ColData { pts, w }
        };
        let pole = |k: usize, jj: usize, i: usize| -> (Point3, f64) {
            let c = &sec[k][jj];
            (c.poles()[i], c.weights().map_or(1.0, |w| w[i]))
        };
        let mut vertex = Vec::with_capacity(topo.n_vert());
        for vx in 0..topo.n_vert() {
            let (l, r) = topo.sides(vx);
            vertex.push(col(&|jj| {
                let left = l.map(|k| {
                    let n = sec[k][jj].poles().len();
                    pole(k, jj, n - 1)
                });
                let right = r.map(|k| pole(k, jj, 0));
                match (left, right) {
                    // The segment scaling makes both weights agree (to rounding); take the
                    // left one, except at vertex 0 where the chain scaling starts.
                    (Some((a, wl)), Some((b, wr))) => {
                        (a + (b - a) * 0.5, if vx == 0 { wr } else { wl })
                    }
                    (Some(a), None) => a,
                    (None, Some(b)) => b,
                    (None, None) => (Point3::ZERO, 1.0),
                }
            }));
        }
        let mut inner = Vec::with_capacity(kseg);
        let mut n_u = Vec::with_capacity(kseg);
        for (k, sk) in sec.iter().enumerate() {
            let n = sk[0].poles().len();
            n_u.push(n);
            let mut v = Vec::with_capacity(n);
            for i in 0..n {
                if i == 0 || i + 1 == n {
                    v.push(ColData {
                        pts: Vec::new(),
                        w: Vec::new(),
                    });
                } else {
                    v.push(col(&|jj| pole(k, jj, i)));
                }
            }
            inner.push(v);
        }
        Columns {
            vertex,
            inner,
            n_u,
            topo: *topo,
        }
    }

    fn vertex(&self, vx: usize) -> &ColData {
        &self.vertex[vx]
    }

    /// Column `i` of patch `k` (vertex columns at both ends).
    fn of(&self, k: usize, i: usize) -> (ColId, &ColData) {
        let n = self.n_u[k];
        if i == 0 {
            let v = self.topo.left_vertex(k);
            (ColId::Vertex(v), &self.vertex[v])
        } else if i + 1 == n {
            let v = self.topo.right_vertex(k);
            (ColId::Vertex(v), &self.vertex[v])
        } else {
            (ColId::Inner(k, i), &self.inner[k][i])
        }
    }

    /// Every distinct column once.
    fn ids(&self) -> impl Iterator<Item = (ColId, &ColData)> {
        let v = self
            .vertex
            .iter()
            .enumerate()
            .map(|(i, c)| (ColId::Vertex(i), c));
        let inner = self.inner.iter().enumerate().flat_map(|(k, cs)| {
            let n = cs.len();
            cs.iter()
                .enumerate()
                .filter(move |(i, _)| *i > 0 && i + 1 < n)
                .map(move |(i, c)| (ColId::Inner(k, i), c))
        });
        v.chain(inner)
    }

    fn all(&self) -> impl Iterator<Item = &ColData> {
        self.ids().map(|(_, c)| c)
    }
}

/// End-derivative rows (homogeneous) per column: `[start d1, start d2, end d1, end d2]`.
struct Rows {
    vertex: Vec<[Option<Vec3>; 4]>,
    inner: Vec<Vec<[Option<Vec3>; 4]>>,
}

impl Rows {
    fn empty(cols: &Columns) -> Rows {
        Rows {
            vertex: vec![[None; 4]; cols.vertex.len()],
            inner: cols
                .inner
                .iter()
                .map(|c| vec![[None; 4]; c.len()])
                .collect(),
        }
    }
    fn set(&mut self, id: ColId, at_end: bool, order: usize, d: Vec3) {
        let slot = usize::from(at_end) * 2 + order - 1;
        match id {
            ColId::Vertex(v) => self.vertex[v][slot] = Some(d),
            ColId::Inner(k, i) => self.inner[k][i][slot] = Some(d),
        }
    }
    fn get(&self, id: ColId) -> [Option<Vec3>; 4] {
        match id {
            ColId::Vertex(v) => self.vertex[v],
            ColId::Inner(k, i) => self.inner[k][i],
        }
    }
}

/// Shared v-interpolation settings.
struct VCtx<'a> {
    q: usize,
    v: &'a [f64],
    closed: bool,
}

/// An interpolated column: Cartesian poles, weights (None when all exactly 1) and v-knots.
#[derive(Clone, Debug)]
struct ColCurve {
    poles: Vec<Point3>,
    weights: Option<Vec<f64>>,
    knots: KnotVector,
}

impl ColCurve {
    fn curve(&self, q: usize) -> NurbsCurve3 {
        NurbsCurve3::new_unchecked(
            q,
            self.knots.clone(),
            self.poles.clone(),
            self.weights.clone(),
        )
    }
}

/// Interpolates one column (homogeneous when any weight differs from 1).
fn interp_column(
    c: &ColData,
    d: [Option<Vec3>; 4],
    ctx: &VCtx<'_>,
) -> Result<ColCurve, NurbsError> {
    let rational = c.w.iter().any(|&w| w != 1.0);
    let ends = |pt: fn(Vec3) -> Option<Vec3>| EndDerivs {
        start: d[0].and_then(pt),
        start2: d[1].and_then(pt),
        end: d[2].and_then(pt),
        end2: d[3].and_then(pt),
    };
    let run3 =
        |pts: &[Point3], e: EndDerivs<Point3>| -> Result<crate::NurbsCurve<Point3>, NurbsError> {
            if ctx.closed {
                fit::closed_core(pts, ctx.v, ctx.q)
            } else {
                fit::interpolate(
                    pts,
                    &InterpOpts {
                        degree: ctx.q,
                        params: Some(ctx.v.to_vec()),
                        ends: e,
                        ..InterpOpts::default()
                    },
                )
            }
        };
    if !rational {
        let r = run3(&c.pts, ends(Some))?;
        return Ok(ColCurve {
            poles: r.poles().to_vec(),
            weights: None,
            knots: r.knots().clone(),
        });
    }
    let hp: Vec<Point3> = c.pts.iter().zip(&c.w).map(|(p, w)| *p * *w).collect();
    let r = run3(&hp, ends(Some))?;
    let wp: Vec<Point2> = c.w.iter().map(|&w| Point2::new(w, 0.0)).collect();
    let zero = |x: Option<Vec3>| x.map(|_| Point2::ZERO);
    let we = EndDerivs {
        start: zero(d[0]),
        start2: zero(d[1]),
        end: zero(d[2]),
        end2: zero(d[3]),
    };
    let rw = if ctx.closed {
        fit::closed_core(&wp, ctx.v, ctx.q)?
    } else {
        fit::interpolate(
            &wp,
            &InterpOpts {
                degree: ctx.q,
                params: Some(ctx.v.to_vec()),
                ends: we,
                ..InterpOpts::default()
            },
        )?
    };
    let mut poles = Vec::with_capacity(r.poles().len());
    let mut weights = Vec::with_capacity(r.poles().len());
    for (h, w) in r.poles().iter().zip(rw.poles()) {
        let w = w.x;
        if !(w > 0.0 && w.is_finite()) {
            return Err(NurbsError::Degenerate(NEG_WEIGHTS));
        }
        poles.push(*h * (1.0 / w));
        weights.push(w);
    }
    Ok(ColCurve {
        poles,
        weights: Some(weights),
        knots: r.knots().clone(),
    })
}

/// Interpolated columns and assembled patches.
struct Built {
    vertex: Vec<NurbsCurve3>,
    patches: Vec<NurbsSurface3>,
}

/// Interpolates every column once and assembles the patches.
fn build(
    cols: &Columns,
    rows: &Rows,
    sec: &[Vec<NurbsCurve3>],
    ctx: &VCtx<'_>,
) -> Result<Built, NurbsError> {
    let vcols: Vec<ColCurve> = cols
        .vertex
        .iter()
        .enumerate()
        .map(|(v, c)| interp_column(c, rows.get(ColId::Vertex(v)), ctx))
        .collect::<Result<_, _>>()?;
    let mut patches = Vec::with_capacity(sec.len());
    for (k, s) in sec.iter().enumerate() {
        let n = cols.n_u[k];
        let mut curves: Vec<std::borrow::Cow<'_, ColCurve>> = Vec::with_capacity(n);
        for i in 0..n {
            let (id, c) = cols.of(k, i);
            match id {
                ColId::Vertex(v) => curves.push(std::borrow::Cow::Borrowed(&vcols[v])),
                ColId::Inner(..) => {
                    curves.push(std::borrow::Cow::Owned(interp_column(
                        c,
                        rows.get(id),
                        ctx,
                    )?));
                }
            }
        }
        let vk = curves[0].knots.clone();
        let nv = curves[0].poles.len();
        let rational = curves.iter().any(|c| c.weights.is_some());
        let mut poles = Vec::with_capacity(n * nv);
        let mut weights = Vec::with_capacity(if rational { n * nv } else { 0 });
        for c in &curves {
            if c.poles.len() != nv {
                return Err(NurbsError::Singular("skin columns"));
            }
            poles.extend_from_slice(&c.poles);
            if rational {
                match &c.weights {
                    Some(w) => weights.extend_from_slice(w),
                    None => weights.extend(std::iter::repeat_n(1.0, nv)),
                }
            }
        }
        let grid = Grid::new(n, nv, poles)?;
        let wgrid = if rational {
            Some(Grid::new(n, nv, weights)?)
        } else {
            None
        };
        let su = &s[0];
        patches.push(NurbsSurface::new_unchecked(
            [su.degree(), ctx.q],
            [su.knots().clone(), vk],
            grid,
            wgrid,
        ));
    }
    Ok(Built {
        vertex: vcols.iter().map(|c| c.curve(ctx.q)).collect(),
        patches,
    })
}
