//! Network preparation (nurbs note §6 step 1): profile × guide crossings, sorting, orientation,
//! trimming to the outer crossings and seam rotation of closed curves.

use crate::{NurbsCurve3, NurbsError, Point3, Tolerance};

/// Sorted, oriented and normalised network.
#[derive(Clone, Debug)]
pub(crate) struct Network {
    /// Profiles in guide order (along the guides), domain `[0, 1]`.
    pub(crate) profiles: Vec<NurbsCurve3>,
    /// Guides in profile order (along the profiles), domain `[0, 1]`.
    pub(crate) guides: Vec<NurbsCurve3>,
    /// Input index of sorted profile `k`.
    pub(crate) p_index: Vec<usize>,
    /// Input index of sorted guide `l`.
    pub(crate) g_index: Vec<usize>,
    /// `u_cross[k][l]`: parameter of sorted guide `l` on sorted profile `k` (strictly
    /// increasing from exactly 0; closed profiles get the closing value 1, open ones end at 1).
    pub(crate) u_cross: Vec<Vec<f64>>,
    /// `v_cross[l][k]`: parameter of sorted profile `k` on sorted guide `l` (same rules).
    pub(crate) v_cross: Vec<Vec<f64>>,
    /// `(input index, input index of the earlier curve it repeats)` for profiles dropped as
    /// duplicates (every crossing within the separation distance of the other's).
    pub(crate) p_alias: Vec<(usize, usize)>,
    /// The same for guides (for example the seam guide of a closed network listed twice).
    pub(crate) g_alias: Vec<(usize, usize)>,
    /// Profiles are closed (the surface is closed in u).
    pub(crate) closed_u: bool,
    /// Guides are closed (the surface is closed in v).
    pub(crate) closed_v: bool,
}

/// One crossing of a profile and a guide.
#[derive(Clone, Copy, Debug)]
struct Crossing {
    s: f64,
    t: f64,
}

/// Deterministic polyline of a curve with two levels of bounding boxes.
struct Poly {
    t: Vec<f64>,
    p: Vec<Point3>,
    /// Segment boxes, already expanded by the margin.
    seg: Vec<(Point3, Point3)>,
    /// Boxes of `CHUNK` consecutive segments.
    chunk: Vec<(Point3, Point3)>,
}

const CHUNK: usize = 16;

/// Maximum Newton seeds per profile × guide pair.
const MAX_SEEDS: usize = 24;

impl Poly {
    fn new(c: &NurbsCurve3, margin_extra: f64) -> Poly {
        let p = c.degree();
        let u = c.knots().as_slice();
        let per = (2 * (p + 1)).max(8);
        let mut t = Vec::new();
        let n_poles = c.poles().len();
        for s in p..n_poles {
            let (a, b) = (u[s], u[s + 1]);
            if b > a {
                for k in 0..per {
                    t.push(a + (b - a) * (k as f64 / per as f64));
                }
            }
        }
        t.push(c.domain().1);
        let pts: Vec<Point3> = t.iter().map(|&x| c.eval(x)).collect();
        let max_len = pts
            .windows(2)
            .map(|w| (w[1] - w[0]).length())
            .fold(0.0f64, f64::max);
        let m = Point3::splat(0.5 * max_len + margin_extra);
        let seg: Vec<(Point3, Point3)> = pts
            .windows(2)
            .map(|w| (w[0].min(w[1]) - m, w[0].max(w[1]) + m))
            .collect();
        let chunk = seg
            .chunks(CHUNK)
            .map(|c| {
                c.iter().fold(
                    (
                        Point3::splat(f64::INFINITY),
                        Point3::splat(f64::NEG_INFINITY),
                    ),
                    |(lo, hi), (a, b)| (lo.min(*a), hi.max(*b)),
                )
            })
            .collect();
        Poly {
            t,
            p: pts,
            seg,
            chunk,
        }
    }
}

fn overlap(a: &(Point3, Point3), b: &(Point3, Point3)) -> bool {
    a.0.x <= b.1.x
        && b.0.x <= a.1.x
        && a.0.y <= b.1.y
        && b.0.y <= a.1.y
        && a.0.z <= b.1.z
        && b.0.z <= a.1.z
}

/// Closest points of segments `p0 p1` and `q0 q1`: `(s, t, distance)` with `s, t ∈ [0, 1]`
/// (Ericson, *Real-Time Collision Detection* §5.1.9).
fn seg_seg(p0: Point3, p1: Point3, q0: Point3, q1: Point3) -> (f64, f64, f64) {
    let d1 = p1 - p0;
    let d2 = q1 - q0;
    let r = p0 - q0;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    let tiny = 1e-300;
    let (s, t);
    if a <= tiny && e <= tiny {
        return (0.0, 0.0, r.length());
    }
    if a <= tiny {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= tiny {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s0 = if denom > 0.0 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t0 = (b * s0 + f) / e;
            if t0 < 0.0 {
                t0 = 0.0;
                s0 = (-c / a).clamp(0.0, 1.0);
            } else if t0 > 1.0 {
                t0 = 1.0;
                s0 = ((b - c) / a).clamp(0.0, 1.0);
            }
            s = s0;
            t = t0;
        }
    }
    let d = (p0 + d1 * s) - (q0 + d2 * t);
    (s, t, d.length())
}

/// Newton iteration on `min |f(s) − g(t)|²` from `(s, t)`, clamped to the domains, with a
/// halving line search. Returns `(s, t, distance)`.
fn refine(f: &NurbsCurve3, g: &NurbsCurve3, mut s: f64, mut t: f64) -> (f64, f64, f64) {
    let (fa, fb) = f.domain();
    let (ga, gb) = g.domain();
    let mut d = (f.eval(s) - g.eval(t)).length();
    for _ in 0..60 {
        let fd = f.derivs(s, 2);
        let gd = g.derivs(t, 2);
        let r = fd[0] - gd[0];
        let (f1, f2, g1, g2) = (fd[1], fd[2], gd[1], gd[2]);
        // Gradient of ½|r|² and its Hessian.
        let gs = r.dot(f1);
        let gt = -r.dot(g1);
        let hss = f1.dot(f1) + r.dot(f2);
        let htt = g1.dot(g1) - r.dot(g2);
        let hst = -f1.dot(g1);
        let det = hss * htt - hst * hst;
        let (mut ds, mut dt) = if det > 0.0 && hss > 0.0 {
            (-(htt * gs - hst * gt) / det, -(hss * gt - hst * gs) / det)
        } else {
            // Not convex here: scaled gradient step.
            let ns = f1.length_squared().max(1e-300);
            let nt = g1.length_squared().max(1e-300);
            (-gs / ns, -gt / nt)
        };
        let mut improved = false;
        for _ in 0..30 {
            let s1 = (s + ds).clamp(fa, fb);
            let t1 = (t + dt).clamp(ga, gb);
            let d1 = (f.eval(s1) - g.eval(t1)).length();
            if d1 < d || (d1 <= d && (s1 - s).abs() + (t1 - t).abs() > 0.0) {
                let moved = (s1 - s).abs() / (fb - fa) + (t1 - t).abs() / (gb - ga);
                s = s1;
                t = t1;
                d = d1;
                improved = moved > 1e-16;
                break;
            }
            ds *= 0.5;
            dt *= 0.5;
        }
        if !improved {
            break;
        }
    }
    (s, t, d)
}

/// All distinct crossings of `f` and `g` within `net_tol`, or the closest distance found.
fn crossings(
    f: &NurbsCurve3,
    pf: &Poly,
    g: &NurbsCurve3,
    pg: &Poly,
    net_tol: f64,
    sep: f64,
) -> Result<Vec<Crossing>, f64> {
    // Candidate segment pairs, sorted by distance.
    let mut cand: Vec<(f64, usize, usize, f64, f64)> = Vec::new();
    for (ca, ba) in pf.chunk.iter().enumerate() {
        for (cb, bb) in pg.chunk.iter().enumerate() {
            if !overlap(ba, bb) {
                continue;
            }
            let ra = ca * CHUNK..((ca + 1) * CHUNK).min(pf.seg.len());
            for a in ra {
                if !overlap(&pf.seg[a], bb) {
                    continue;
                }
                let rb = cb * CHUNK..((cb + 1) * CHUNK).min(pg.seg.len());
                for b in rb {
                    if !overlap(&pf.seg[a], &pg.seg[b]) {
                        continue;
                    }
                    let (x, y, d) = seg_seg(pf.p[a], pf.p[a + 1], pg.p[b], pg.p[b + 1]);
                    cand.push((d, a, b, x, y));
                }
            }
        }
    }
    cand.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)).then(x.2.cmp(&y.2)));
    let mut seeds: Vec<(usize, usize, f64, f64)> = Vec::new();
    for &(_, a, b, x, y) in &cand {
        if seeds.len() >= MAX_SEEDS {
            break;
        }
        if seeds
            .iter()
            .any(|&(a2, b2, _, _)| a.abs_diff(a2) <= 2 && b.abs_diff(b2) <= 2)
        {
            continue;
        }
        let s = pf.t[a] + (pf.t[a + 1] - pf.t[a]) * x;
        let t = pg.t[b] + (pg.t[b + 1] - pg.t[b]) * y;
        seeds.push((a, b, s, t));
    }
    let mut refined: Vec<(f64, f64, f64)> = seeds
        .iter()
        .map(|&(_, _, s, t)| refine(f, g, s, t))
        .collect();
    refined.sort_by(|x, y| x.2.total_cmp(&y.2));
    let best = refined.first().map(|r| r.2);
    let mut out: Vec<(Crossing, Point3)> = Vec::new();
    for &(s, t, d) in &refined {
        if d > net_tol {
            continue;
        }
        let q = f.eval(s);
        if out.iter().all(|(_, q2)| (q - *q2).length() > sep) {
            out.push((Crossing { s, t }, q));
        }
    }
    if out.is_empty() {
        let d = best.unwrap_or_else(|| {
            // No overlapping boxes: the sampled minimum distance.
            let mut m = f64::INFINITY;
            for a in &pf.p {
                for b in &pg.p {
                    m = m.min((*a - *b).length());
                }
            }
            m
        });
        return Err(d.max(net_tol * (1.0 + 1e-12)));
    }
    Ok(out.into_iter().map(|(c, _)| c).collect())
}

/// Whether `w` runs forward (`Some(false)`) or backward (`Some(true)` = flip) along a curve;
/// cyclically when `closed`. `None` if neither.
fn direction(w: &[f64], closed: bool) -> Option<bool> {
    let m = w.len();
    if m < 2 {
        return Some(false);
    }
    if !closed {
        if w.windows(2).all(|x| x[1] > x[0]) {
            return Some(false);
        }
        if w.windows(2).all(|x| x[1] < x[0]) {
            return Some(true);
        }
        return None;
    }
    let desc = (0..m).filter(|&k| w[(k + 1) % m] < w[k]).count();
    let asc = (0..m).filter(|&k| w[(k + 1) % m] > w[k]).count();
    if asc + desc != m {
        return None; // equal parameters
    }
    if desc == 1 {
        Some(false)
    } else if asc == 1 {
        Some(true)
    } else {
        None
    }
}

/// Whether closed curve `c` (crossed at `s`) runs against the reference `r` (crossed at
/// `sr`): their tangents at the crossings point apart. Used when a closed family has only two
/// crossing curves.
fn orient_pair(c: &NurbsCurve3, s: f64, r: &NurbsCurve3, sr: f64) -> bool {
    c.derivs(s, 1)[1].dot(r.derivs(sr, 1)[1]) < 0.0
}

/// Snap distance for crossings at a curve end, relative to the parameter range.
const END_SNAP: f64 = 1e-9;

/// Trims an open curve to `[row[0], row[last]]` or rotates a closed curve's seam to `row[0]`,
/// normalises the domain to `[0, 1]` and returns the normalised crossing parameters (closed:
/// plus the closing value 1).
fn normalise(
    c: &NurbsCurve3,
    row: &[f64],
    closed: bool,
    tol: &Tolerance,
) -> Result<(NurbsCurve3, Vec<f64>), NurbsError> {
    let (a, b) = c.domain();
    let len = b - a;
    let snap = END_SNAP * len;
    let (curve, mapped): (NurbsCurve3, Vec<f64>) = if closed {
        let s0 = row[0];
        if s0 - a <= snap || b - s0 <= snap {
            let mapped = row
                .iter()
                .enumerate()
                .map(|(k, &x)| {
                    if k == 0 {
                        a
                    } else if x - a <= snap {
                        b // a later crossing at the seam start sits at the end
                    } else {
                        x
                    }
                })
                .collect();
            (c.clone(), mapped)
        } else {
            let (first, second) = c.split(s0)?;
            let j = second.join(
                &first,
                &Tolerance {
                    linear: tol.linear.max(1e-9 * len),
                    ..*tol
                },
            )?;
            let mapped = row
                .iter()
                .enumerate()
                .map(|(k, &x)| {
                    if k == 0 {
                        s0
                    } else if x >= s0 {
                        x
                    } else {
                        x + len
                    }
                })
                .collect();
            (j, mapped)
        }
    } else {
        let (mut t0, mut t1) = (row[0], row[row.len() - 1]);
        if t0 - a <= snap {
            t0 = a;
        }
        if b - t1 <= snap {
            t1 = b;
        }
        let cur = if t0 > a || t1 < b {
            c.segment(t0, t1)?
        } else {
            c.clone()
        };
        let mut m = row.to_vec();
        m[0] = t0;
        let last = m.len() - 1;
        m[last] = t1;
        (cur, m)
    };
    let (lo, hi) = curve.domain();
    let mut out: Vec<f64> = mapped
        .iter()
        .map(|&x| ((x - lo) / (hi - lo)).clamp(0.0, 1.0))
        .collect();
    out[0] = 0.0;
    if closed {
        out.push(1.0);
    } else {
        let last = out.len() - 1;
        out[last] = 1.0;
    }
    if !out.windows(2).all(|w| w[1] > w[0]) {
        return Err(NurbsError::Degenerate(
            "two network curves cross a curve at the same point",
        ));
    }
    Ok((curve.reparametrized((0.0, 1.0)), out))
}

/// Finds every crossing, sorts and orients the network (nurbs note §6 step 1).
pub(crate) fn prepare(
    profiles: &[NurbsCurve3],
    guides: &[NurbsCurve3],
    net_tol: f64,
    diag: f64,
) -> Result<Network, NurbsError> {
    let (np, ng) = (profiles.len(), guides.len());
    let closed_tol = Tolerance {
        linear: net_tol,
        angular: 1e-9,
    };
    let closed_of = |cs: &[NurbsCurve3], what: &'static str| -> Result<bool, NurbsError> {
        let n = cs.iter().filter(|c| c.is_closed(&closed_tol)).count();
        if n == 0 {
            Ok(false)
        } else if n == cs.len() {
            Ok(true)
        } else {
            Err(NurbsError::Incompatible(format!(
                "{what}: some curves are closed and some are open"
            )))
        }
    };
    let closed_u = closed_of(profiles, "profiles")?;
    let closed_v = closed_of(guides, "guides")?;
    let margin = 2.0 * net_tol;
    let pp: Vec<Poly> = profiles.iter().map(|c| Poly::new(c, margin)).collect();
    let pg: Vec<Poly> = guides.iter().map(|c| Poly::new(c, margin)).collect();
    let sep = (10.0 * net_tol).max(1e-9 * diag);
    // u[i][j] on profile i, v[i][j] on guide j (input indices).
    let mut u = vec![vec![0.0; ng]; np];
    let mut v = vec![vec![0.0; ng]; np];
    for i in 0..np {
        for j in 0..ng {
            match crossings(&profiles[i], &pp[i], &guides[j], &pg[j], net_tol, sep) {
                Err(distance) => {
                    return Err(NurbsError::NetworkMiss {
                        profile: i,
                        guide: j,
                        distance,
                    });
                }
                Ok(c) if c.len() > 1 => {
                    return Err(NurbsError::NetworkMultiple {
                        profile: i,
                        guide: j,
                    });
                }
                Ok(c) => {
                    u[i][j] = c[0].s;
                    v[i][j] = c[0].t;
                }
            }
        }
    }
    // Duplicate curves (same crossings as an earlier curve) are dropped.
    let same_guides = |j: usize, k: usize| {
        (0..np).all(|i| (profiles[i].eval(u[i][j]) - profiles[i].eval(u[i][k])).length() <= sep)
    };
    let same_profiles = |i: usize, k: usize| {
        (0..ng).all(|j| (guides[j].eval(v[i][j]) - guides[j].eval(v[k][j])).length() <= sep)
    };
    let mut g_alias = Vec::new();
    let mut g_act: Vec<usize> = Vec::new();
    for j in 0..ng {
        match g_act.iter().find(|&&k| same_guides(j, k)) {
            Some(&k) => g_alias.push((j, k)),
            None => g_act.push(j),
        }
    }
    let mut p_alias = Vec::new();
    let mut p_act: Vec<usize> = Vec::new();
    for i in 0..np {
        match p_act.iter().find(|&&k| same_profiles(i, k)) {
            Some(&k) => p_alias.push((i, k)),
            None => p_act.push(i),
        }
    }
    if p_act.len() < 2 || g_act.len() < 2 {
        return Err(NurbsError::Degenerate(
            "a Gordon network needs at least two distinct profiles and guides",
        ));
    }
    // With two crossings a cyclic order cannot tell the orientation of a closed curve; it
    // comes from the tangents at the first crossing instead (see `orient_pair`).
    // Guide order along the first profile, profile flips. That profile runs forward by
    // construction (closed: cyclically, from its smallest crossing).
    let p_ref = p_act[0];
    let mut g_order = g_act.clone();
    g_order.sort_by(|&a, &b| u[p_ref][a].total_cmp(&u[p_ref][b]).then(a.cmp(&b)));
    let mut flip_p = vec![false; np];
    for &i in &p_act {
        let w: Vec<f64> = g_order.iter().map(|&j| u[i][j]).collect();
        if closed_u && g_order.len() == 2 {
            let j = g_order[0];
            flip_p[i] = orient_pair(&profiles[i], u[i][j], &profiles[p_ref], u[p_ref][j]);
            continue;
        }
        flip_p[i] = direction(&w, closed_u).ok_or_else(|| {
            NurbsError::Incompatible(format!(
                "the guides cross profile {i} in a different order than profile {p_ref}"
            ))
        })?;
    }
    // Profile order along the first guide, guide flips.
    let g0 = g_order[0];
    let mut p_order = p_act.clone();
    p_order.sort_by(|&a, &b| v[a][g0].total_cmp(&v[b][g0]).then(a.cmp(&b)));
    let mut flip_g = vec![false; ng];
    for &j in &g_act {
        let w: Vec<f64> = p_order.iter().map(|&i| v[i][j]).collect();
        if closed_v && p_order.len() == 2 {
            let i = p_order[0];
            flip_g[j] = orient_pair(&guides[j], v[i][j], &guides[g0], v[i][g0]);
            continue;
        }
        flip_g[j] = direction(&w, closed_v).ok_or_else(|| {
            NurbsError::Incompatible(format!(
                "the profiles cross guide {j} in a different order than guide {g0}"
            ))
        })?;
    }
    let flipped = |c: &NurbsCurve3, x: f64, f: bool| {
        if f {
            let (a, b) = c.domain();
            (a + b) - x
        } else {
            x
        }
    };
    // Apply the flips. Profile 0 and guide g0 define the orders and are never flipped, so the
    // orders stay valid.
    let prof_f: Vec<NurbsCurve3> = (0..np)
        .map(|i| {
            if flip_p[i] {
                profiles[i].reversed()
            } else {
                profiles[i].clone()
            }
        })
        .collect();
    let guide_f: Vec<NurbsCurve3> = (0..ng)
        .map(|j| {
            if flip_g[j] {
                guides[j].reversed()
            } else {
                guides[j].clone()
            }
        })
        .collect();
    for i in 0..np {
        for j in 0..ng {
            u[i][j] = flipped(&profiles[i], u[i][j], flip_p[i]);
            v[i][j] = flipped(&guides[j], v[i][j], flip_g[j]);
        }
    }
    let mut out_p = Vec::with_capacity(np);
    let mut u_cross = Vec::with_capacity(np);
    for &i in &p_order {
        let row: Vec<f64> = g_order.iter().map(|&j| u[i][j]).collect();
        let (c, r) = normalise(&prof_f[i], &row, closed_u, &closed_tol)?;
        out_p.push(c);
        u_cross.push(r);
    }
    let mut out_g = Vec::with_capacity(ng);
    let mut v_cross = Vec::with_capacity(ng);
    for &j in &g_order {
        let row: Vec<f64> = p_order.iter().map(|&i| v[i][j]).collect();
        let (c, r) = normalise(&guide_f[j], &row, closed_v, &closed_tol)?;
        out_g.push(c);
        v_cross.push(r);
    }
    Ok(Network {
        profiles: out_p,
        guides: out_g,
        p_index: p_order,
        g_index: g_order,
        u_cross,
        v_cross,
        p_alias,
        g_alias,
        closed_u,
        closed_v,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segment_distance() {
        let (s, t, d) = seg_seg(
            Point3::ZERO,
            Point3::X,
            Point3::new(0.5, -1.0, 1.0),
            Point3::new(0.5, 1.0, 1.0),
        );
        assert!((s - 0.5).abs() < 1e-15 && (t - 0.5).abs() < 1e-15 && (d - 1.0).abs() < 1e-15);
    }

    #[test]
    fn directions() {
        assert_eq!(direction(&[0.1, 0.2, 0.3], false), Some(false));
        assert_eq!(direction(&[0.3, 0.2, 0.1], false), Some(true));
        assert_eq!(direction(&[0.1, 0.3, 0.2], false), None);
        assert_eq!(direction(&[0.5, 0.7, 0.1], true), Some(false));
        assert_eq!(direction(&[0.5, 0.1, 0.7], true), Some(true));
        assert_eq!(direction(&[0.1, 0.5, 0.3, 0.7], true), None);
    }
}
