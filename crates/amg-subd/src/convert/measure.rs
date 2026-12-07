//! Accuracy of a conversion (FRM-06 Done-when 2 and 3): G1 angles across patch sides (9
//! samples per side) and deviation from the limit surface (16×16 samples per patch).

use amg_core::{Point3, Vec3};
use amg_nurbs::NurbsSurface3;
use rayon::prelude::*;

use super::build::Built;
use super::plan::{CORNER, Cross, DomainMap, Plan, cross};
use super::{ConversionReport, DEVIATION_BUDGET_EV, G1_BUDGET_EV};
use crate::cage::SubdCage;
use crate::eval::PatchTable;

/// Samples per patch side for G1.
const SIDE_SAMPLES: usize = 9;
/// Samples per direction for the deviation.
const DEV_SAMPLES: usize = 16;
/// Fraction of a budget a vertex group must stay under before its corner cell is final.
const MARGIN: f64 = 0.8;

/// Where a domain lies on the output patches.
pub(crate) struct Placed<'a> {
    pub surface: &'a NurbsSurface3,
    /// In a packed patch: its index, the domain turned into the grid's frame, and its cell.
    pub grid: Option<(usize, DomainMap, [f64; 2])>,
}

impl<'a> Placed<'a> {
    /// A domain with its own patch.
    pub fn own(b: &'a Built) -> Placed<'a> {
        Placed {
            surface: &b.surface,
            grid: None,
        }
    }

    /// Parameter on [`Placed::surface`] of the point `st` of domain `m`.
    fn param(&self, m: &DomainMap, st: [f64; 2]) -> [f64; 2] {
        match &self.grid {
            None => st,
            Some((_, turned, cell)) => {
                let q = turned.local(m.uv(st));
                [cell[0] + q[0], cell[1] + q[1]]
            }
        }
    }

    /// Both domains are in the same packed patch.
    fn joined(&self, other: &Placed<'_>) -> bool {
        match (&self.grid, &other.grid) {
            (Some(a), Some(b)) => a.0 == b.0,
            _ => false,
        }
    }
}

/// One G1 sample: normal angle (rad), position gap (mm), at an extraordinary corner side.
#[derive(Copy, Clone, Debug)]
struct SideSample {
    angle: f64,
    gap: f64,
    ev: bool,
}

/// Unit normal and point of a patch at `st`.
fn point_normal(s: &NurbsSurface3, st: [f64; 2]) -> (Point3, Option<Vec3>) {
    let d = s.derivs(st[0], st[1], 1);
    let n = d.d[1][0].cross(d.d[0][1]);
    let l = n.length();
    (d.d[0][0], (l > 1e-300 && l.is_finite()).then(|| n / l))
}

/// Point at `t` along patch side `k` (CCW).
fn side_point(k: usize, t: f64) -> [f64; 2] {
    let a = CORNER[k];
    let b = CORNER[(k + 1) % 4];
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
}

/// G1 samples of side `k` of domain `di` (empty for a boundary or infinitely sharp side, and
/// inside a packed patch).
fn side_samples(
    cage: &SubdCage,
    plan: &Plan,
    placed: &[Placed<'_>],
    di: usize,
    k: usize,
) -> Vec<SideSample> {
    let d = &plan.domains[di];
    let m = &d.map;
    let root = m.root_side(k);
    let mut out = Vec::with_capacity(SIDE_SAMPLES);
    for i in 0..SIDE_SAMPLES {
        let t = i as f64 / (SIDE_SAMPLES - 1) as f64;
        let st = side_point(k, t);
        let uv = m.uv(st);
        let (face, sub, uv2, exclude) = match root {
            Some(r) => match cross(cage, m.face, m.root_sub, r, uv) {
                Cross::Sharp => return Vec::new(),
                Cross::Smooth(f, s, q) => (f, s, q, None),
            },
            None => (m.face, m.root_sub, uv, Some(di)),
        };
        let Some(dj) = plan.locate(face, sub, uv2, exclude) else {
            continue;
        };
        if placed[di].joined(&placed[dj]) {
            return Vec::new();
        }
        let other = &plan.domains[dj];
        let st2 = other.map.local(uv2);
        let (p1, n1) = point_normal(placed[di].surface, placed[di].param(m, st));
        let (p2, n2) = point_normal(placed[dj].surface, placed[dj].param(&other.map, st2));
        let angle = match (n1, n2) {
            (Some(a), Some(b)) => a.cross(b).length().atan2(a.dot(b)),
            _ => std::f64::consts::PI,
        };
        let ev_side = |dom: &super::plan::Domain, kk: Option<usize>| {
            dom.ev.is_some() && kk.is_some_and(|kk| kk == 0 || kk == 3)
        };
        // The neighbour's side: the one its point lies on that is an extraordinary side.
        let other_ev = other.ev.is_some() && (st2[0].abs() < 1e-12 || st2[1].abs() < 1e-12);
        out.push(SideSample {
            angle,
            gap: (p1 - p2).length(),
            ev: ev_side(d, Some(k)) || other_ev,
        });
    }
    out
}

/// Deviation of domain `di` from the limit surface, mm.
fn deviation(table: &PatchTable, plan: &Plan, placed: &[Placed<'_>], di: usize) -> f64 {
    let d = &plan.domains[di];
    let at = &placed[di];
    let h = if d.ev.is_some() { d.map.h } else { 0.0 };
    let mut worst = 0.0f64;
    for i in 0..DEV_SAMPLES {
        for j in 0..DEV_SAMPLES {
            let st = [
                i as f64 / (DEV_SAMPLES - 1) as f64,
                j as f64 / (DEV_SAMPLES - 1) as f64,
            ];
            let q = at.param(&d.map, st);
            let p = at.surface.eval(q[0], q[1]);
            let uv = d.map.uv(st);
            let dev = if st[0] < h && st[1] < h {
                project(table, d.map.face, d.map.root_sub, uv, p)
            } else {
                let e = table.eval(d.map.face, d.map.root_sub, uv);
                (p - e.point).length()
            };
            worst = worst.max(dev);
        }
    }
    worst
}

/// Distance from `p` to the limit surface over root domain `(face, sub)`: Gauss–Newton from
/// `uv0` on the exact evaluation, clamped to the domain. The closest point over one root
/// domain is at least as far as the closest point over the whole surface, so this is an upper
/// bound of the true distance (and equal to it away from the domain's boundary).
fn project(
    table: &PatchTable,
    face: crate::cage::FaceId,
    sub: u8,
    uv0: [f64; 2],
    p: Point3,
) -> f64 {
    let mut uv = uv0;
    let mut best = f64::INFINITY;
    for _ in 0..PROJECT_ITERS {
        let e = table.eval(face, sub, uv);
        let r = e.point - p;
        best = best.min(r.length());
        let (a, b, c) = (e.du.dot(e.du), e.du.dot(e.dv), e.dv.dot(e.dv));
        let (g0, g1) = (e.du.dot(r), e.dv.dot(r));
        let det = a * c - b * b;
        if !(det.is_finite() && det > 1e-300) {
            break;
        }
        let du = -(c * g0 - b * g1) / det;
        let dv = -(a * g1 - b * g0) / det;
        let next = [(uv[0] + du).clamp(0.0, 1.0), (uv[1] + dv).clamp(0.0, 1.0)];
        if (next[0] - uv[0]).abs() + (next[1] - uv[1]).abs() < 1e-14 {
            break;
        }
        uv = next;
    }
    best
}

/// Gauss–Newton steps of [`project`].
const PROJECT_ITERS: usize = 8;

/// A checked group: its index, whether it misses the margin, and `(domain, deviation)` of each
/// of its patches.
pub(crate) type GroupCheck = (usize, bool, Vec<(usize, f64)>);

/// Checks groups `groups` (indices into `plan.groups`): whether a corner side or the
/// deviation of one of its patches exceeds [`MARGIN`] of the budget, and the deviation of each
/// of its patches.
pub(crate) fn check_groups(
    cage: &SubdCage,
    table: &PatchTable,
    plan: &Plan,
    placed: &[Placed<'_>],
    diag: f64,
    groups: &[usize],
) -> Vec<GroupCheck> {
    groups
        .par_iter()
        .map(|&gi| {
            let ds = &plan.groups[gi].domains;
            let measured: Vec<(usize, f64, f64)> = ds
                .par_iter()
                .map(|&di| {
                    let angle = [0, 3]
                        .iter()
                        .flat_map(|&k| side_samples(cage, plan, placed, di, k))
                        .map(|s| s.angle)
                        .fold(0.0, f64::max);
                    (di, angle, deviation(table, plan, placed, di))
                })
                .collect();
            let fails = measured.iter().any(|&(_, angle, dev)| {
                angle > MARGIN * G1_BUDGET_EV || dev > MARGIN * DEVIATION_BUDGET_EV * diag
            });
            (
                gi,
                fails,
                measured.into_iter().map(|(di, _, dev)| (di, dev)).collect(),
            )
        })
        .collect()
}

/// The full report, with one patch per domain (a packed conversion sets its own counts).
pub(crate) fn report(
    cage: &SubdCage,
    table: &PatchTable,
    plan: &Plan,
    placed: &[Placed<'_>],
    diag: f64,
    devs: &[Option<f64>],
) -> ConversionReport {
    let per: Vec<(f64, bool, Vec<SideSample>)> = (0..plan.domains.len())
        .into_par_iter()
        .with_min_len(8)
        .map(|di| {
            let dev = devs[di].unwrap_or_else(|| deviation(table, plan, placed, di));
            let sides = (0..4)
                .flat_map(|k| side_samples(cage, plan, placed, di, k))
                .collect();
            (dev, plan.domains[di].ev.is_some(), sides)
        })
        .collect();
    let mut r = ConversionReport {
        patches: plan.domains.len(),
        packed_patches: 0,
        extraordinary_vertices: plan.groups.len(),
        max_deviation: 0.0,
        max_g1_angle_ev: 0.0,
        max_g1_angle_regular: 0.0,
        max_deviation_regular: 0.0,
        max_deviation_ev: 0.0,
        max_gap: 0.0,
        ev_patches: 0,
        bbox_diagonal: diag,
        g1_samples: 0,
    };
    for (dev, ev, sides) in per {
        if ev {
            r.ev_patches += 1;
            r.max_deviation_ev = r.max_deviation_ev.max(dev);
        } else {
            r.max_deviation_regular = r.max_deviation_regular.max(dev);
        }
        for s in sides {
            r.g1_samples += 1;
            r.max_gap = r.max_gap.max(s.gap);
            if s.ev {
                r.max_g1_angle_ev = r.max_g1_angle_ev.max(s.angle);
            } else {
                r.max_g1_angle_regular = r.max_g1_angle_regular.max(s.angle);
            }
        }
    }
    r.max_deviation = r.max_deviation_ev.max(r.max_deviation_regular);
    r
}
