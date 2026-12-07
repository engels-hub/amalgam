//! One patch's B-spline surface (FRM-06): exact cells from the patch table, the corner cell
//! of an extraordinary vertex fitted (see the module docs of [`super`]).

use amg_core::{Point3, Vec3};
use amg_nurbs::{Grid, KnotVector, NurbsSurface, NurbsSurface3};

use super::ExtraordinaryMode;
use super::pack::{Grid as PatchGrid, GridMap};
use super::plan::{Domain, Plan};
use crate::error::SubdError;
use crate::eval::{PatchTable, SurfaceEval};

/// A built patch.
#[derive(Clone, Debug)]
pub(crate) struct Built {
    pub surface: NurbsSurface3,
}

/// Inverse of the cubic Bernstein collocation matrix at `0, ⅓, ⅔, 1`: Bézier points from
/// four samples.
const INTERP: [[f64; 4]; 4] = [
    [1.0, 0.0, 0.0, 0.0],
    [-5.0 / 6.0, 3.0, -1.5, 1.0 / 3.0],
    [1.0 / 3.0, -1.5, 3.0, -5.0 / 6.0],
    [0.0, 0.0, 0.0, 1.0],
];

/// Weight of the G1 rows of the twist fit (cross-boundary derivative ⟂ exact normal).
const W_G1: f64 = 1.0;
/// Weight of the normal-distance rows of the twist fit.
const W_NORMAL: f64 = 1.0;
/// Weight of the parameter-wise rows (they fix the tangential part of the twist).
const W_PARAM: f64 = 0.05;
/// Samples along a corner edge (fits) and per direction in the corner cell.
const FIT_SAMPLES: usize = 16;

pub(crate) type Net = [[Point3; 4]; 4];

/// Builds the surface of domain `d`.
pub(crate) fn build(
    table: &PatchTable,
    d: &Domain,
    mode: ExtraordinaryMode,
) -> Result<Built, SubdError> {
    let exact = |st: [f64; 2]| table.eval(d.map.face, d.map.root_sub, d.map.uv(st));
    let h = if d.ev.is_some() { d.map.h } else { 0.0 };
    let (us, vs) = knot_lines(d, h);
    let (ku, kv) = (flatten(&us, h, 1.0), flatten(&vs, h, 1.0));
    // Bézier net of every cell but the corner cell.
    let nets: Vec<Vec<Option<Net>>> = (0..us.len() - 1)
        .map(|a| {
            (0..vs.len() - 1)
                .map(|b| {
                    (h == 0.0 || a > 0 || b > 0).then(|| {
                        cell_net(|s| exact(s).point, [us[a], us[a + 1]], [vs[b], vs[b + 1]])
                    })
                })
                .collect()
        })
        .collect();
    let (nu, nv) = (ku.len() - 4, kv.len() - 4);
    let mut poles = control_points((&ku, &kv), (&us, &vs), &nets, h > 0.0);
    if h > 0.0 {
        let o = d.map.uv([0.0, 0.0]);
        let axis = |st: [f64; 2]| {
            let q = d.map.uv(st);
            [q[0] - o[0], q[1] - o[1]]
        };
        let axes = [axis([1.0, 0.0]), axis([0.0, 1.0])];
        corner(&exact, &mut poles, (&ku, &kv), nv, h, axes, mode)?;
    }
    Ok(Built {
        surface: surface(&ku, &kv, nu, nv, poles)?,
    })
}

/// Builds the surface of a packed grid on `[0, w] × [0, h]`, one unit square per cage quad:
/// the cells of all its domains on one pair of knot vectors with simple interior knots.
pub(crate) fn build_grid(
    table: &PatchTable,
    plan: &Plan,
    g: &PatchGrid,
    map: &GridMap,
) -> Result<Built, SubdError> {
    let rows = g.size[1];
    let mut lines = [Vec::new(), Vec::new()];
    for (c, (cell, m)) in g.cells.iter().zip(&map.cells).enumerate() {
        let at = [(c / rows) as f64, (c % rows) as f64];
        for (lo, s) in &plan.domains[cell.domain].leaves {
            for q in [m.local(*lo), m.local([lo[0] + s, lo[1] + s])] {
                lines[0].push(at[0] + q[0]);
                lines[1].push(at[1] + q[1]);
            }
        }
    }
    for l in &mut lines {
        // Whole numbers plus dyadic fractions: exact in f64.
        l.sort_by(f64::total_cmp);
        l.dedup();
    }
    let [us, vs] = lines;
    let (ku, kv) = (
        flatten(&us, 0.0, g.size[0] as f64),
        flatten(&vs, 0.0, rows as f64),
    );
    let span = |l: &[f64], a: usize| {
        let cell = l[a].floor();
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "a cell index"
        )]
        (cell as usize, [l[a] - cell, l[a + 1] - cell])
    };
    let nets: Vec<Vec<Option<Net>>> = (0..us.len() - 1)
        .map(|a| {
            let (i, u) = span(&us, a);
            (0..vs.len() - 1)
                .map(|b| {
                    let (j, v) = span(&vs, b);
                    let m = &map.cells[i * rows + j];
                    Some(cell_net(
                        |st| table.eval(m.face, m.root_sub, m.uv(st)).point,
                        u,
                        v,
                    ))
                })
                .collect()
        })
        .collect();
    let poles = control_points((&ku, &kv), (&us, &vs), &nets, false);
    Ok(Built {
        surface: surface(&ku, &kv, ku.len() - 4, kv.len() - 4, poles)?,
    })
}

/// The B-spline control points (`u` major) over the cells' Bézier nets; those that only the
/// missing corner cell determines stay zero.
fn control_points(
    (ku, kv): (&[f64], &[f64]),
    (us, vs): (&[f64], &[f64]),
    nets: &[Vec<Option<Net>>],
    corner: bool,
) -> Vec<Point3> {
    let (nu, nv) = (ku.len() - 4, kv.len() - 4);
    let cu: Vec<(usize, [f64; 4])> = (0..nu).map(|i| dual(ku, us, i, corner)).collect();
    let cv: Vec<(usize, [f64; 4])> = (0..nv).map(|j| dual(kv, vs, j, corner)).collect();
    let mut poles = vec![Point3::ZERO; nu * nv];
    for (i, (a, wu)) in cu.iter().enumerate() {
        for (j, (b, wv)) in cv.iter().enumerate() {
            if let Some(net) = &nets[*a][*b] {
                let mut p = Vec3::ZERO;
                for (k, wk) in wu.iter().enumerate() {
                    for (l, wl) in wv.iter().enumerate() {
                        p += net[k][l] * (wk * wl);
                    }
                }
                poles[i * nv + j] = p;
            }
        }
    }
    poles
}

/// Knot lines in u and v: every leaf boundary, the corner cell's lines when `h > 0` (and none
/// inside it).
fn knot_lines(d: &Domain, h: f64) -> (Vec<f64>, Vec<f64>) {
    let mut us = vec![0.0, 1.0];
    let mut vs = vec![0.0, 1.0];
    for (lo, s) in &d.leaves {
        us.extend([lo[0], lo[0] + s]);
        vs.extend([lo[1], lo[1] + s]);
    }
    let tidy = |v: &mut Vec<f64>| {
        for x in v.iter_mut() {
            *x = x.clamp(0.0, 1.0);
        }
        if h > 0.0 {
            v.retain(|&x| x == 0.0 || x >= h * (1.0 - 1e-9));
            v.push(h);
        }
        v.sort_by(f64::total_cmp);
        v.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    };
    tidy(&mut us);
    tidy(&mut vs);
    (us, vs)
}

/// Clamped cubic knot vector over `lines` from 0 to `end` (simple interior knots, `h` doubled).
fn flatten(lines: &[f64], h: f64, end: f64) -> Vec<f64> {
    let mut k = vec![0.0; 4];
    for &x in &lines[1..lines.len() - 1] {
        k.push(x);
        // Lines are dyadic fractions: `h` is one of them exactly.
        if h > 0.0 && (x - h).abs() < 1e-15 {
            k.push(x);
        }
    }
    k.extend([end; 4]);
    k
}

/// The Bézier net of the polynomial `f` on the cell `[u0, u1] × [v0, v1]` (exact for a bicubic
/// `f`): 4×4 samples, then [`INTERP`] in both directions.
pub(crate) fn cell_net(f: impl Fn([f64; 2]) -> Point3, u: [f64; 2], v: [f64; 2]) -> Net {
    let mut s = [[Point3::ZERO; 4]; 4];
    for (i, row) in s.iter_mut().enumerate() {
        for (j, p) in row.iter_mut().enumerate() {
            *p = f([
                u[0] + (u[1] - u[0]) * i as f64 / 3.0,
                v[0] + (v[1] - v[0]) * j as f64 / 3.0,
            ]);
        }
    }
    let mut t = [[Point3::ZERO; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            t[i][j] = (0..4).map(|k| s[k][j] * INTERP[i][k]).sum();
        }
    }
    let mut b = [[Point3::ZERO; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            b[i][j] = (0..4).map(|l| t[i][l] * INTERP[j][l]).sum();
        }
    }
    b
}

/// Polar form (blossom) of the cubic Bernstein basis at `(s₁, s₂, s₃)`.
pub(crate) fn blossom_weights(s: [f64; 3]) -> [f64; 4] {
    let [a, b, c] = s;
    let (x, y, z) = (1.0 - a, 1.0 - b, 1.0 - c);
    [
        x * y * z,
        a * y * z + x * b * z + x * y * c,
        a * b * z + a * y * c + x * b * c,
        a * b * c,
    ]
}

/// Control point `i` of a C2 (C1 at a double knot) piecewise cubic as a combination of one
/// cell's Bézier points: the cell (index into `lines`) and the weights (dual functional:
/// the blossom at the knots `t[i+1..i+4]`). With `corner`, cells other than 0 are preferred
/// (the corner cell has no Bézier net yet).
pub(crate) fn dual(t: &[f64], lines: &[f64], i: usize, corner: bool) -> (usize, [f64; 4]) {
    let spans: Vec<usize> = (i..=i + 3)
        .filter(|&j| j + 1 < t.len() && t[j] < t[j + 1])
        .collect();
    let mid = i as f64 + 1.5;
    let pick = spans
        .iter()
        .copied()
        .filter(|&j| !corner || t[j] > 0.0)
        .min_by(|&a, &b| (a as f64 - mid).abs().total_cmp(&(b as f64 - mid).abs()))
        .or_else(|| spans.first().copied())
        .unwrap_or(3);
    let (a0, a1) = (t[pick], t[pick + 1]);
    let cell = lines
        .iter()
        .position(|&x| (x - a0).abs() < 1e-12)
        .unwrap_or(0)
        .min(lines.len() - 2);
    let rel = |x: f64| (x - a0) / (a1 - a0);
    (
        cell,
        blossom_weights([rel(t[i + 1]), rel(t[i + 2]), rel(t[i + 3])]),
    )
}

fn surface(
    ku: &[f64],
    kv: &[f64],
    nu: usize,
    nv: usize,
    poles: Vec<Point3>,
) -> Result<NurbsSurface3, SubdError> {
    let err = |e: amg_nurbs::NurbsError| SubdError::Degenerate(format!("conversion patch: {e}"));
    let grid = Grid::new(nu, nv, poles).map_err(err)?;
    let ku = KnotVector::new(ku.to_vec()).map_err(err)?;
    let kv = KnotVector::new(kv.to_vec()).map_err(err)?;
    NurbsSurface::new([3, 3], [ku, kv], grid, None).map_err(err)
}

/// `B₁(x) = 3x(1 − x)²`: the corner handle's basis function on the corner cell.
fn b1(x: f64) -> f64 {
    3.0 * x * (1.0 - x) * (1.0 - x)
}

/// Unit normal of an exact evaluation (`None` where the tangents are degenerate).
fn normal(e: &SurfaceEval) -> Option<Vec3> {
    e.normal()
}

/// The four free control points of the corner cell: limit point, edge handles, twist.
fn corner(
    exact: &impl Fn([f64; 2]) -> SurfaceEval,
    poles: &mut [Point3],
    (ku, kv): (&[f64], &[f64]),
    nv: usize,
    h: f64,
    axes: [[f64; 2]; 2],
    mode: ExtraordinaryMode,
) -> Result<(), SubdError> {
    let nu = poles.len() / nv;
    let at = |i: usize, j: usize| i * nv + j;
    let e0 = exact([0.0, 0.0]);
    let p = e0.point;
    // Directions of the corner edges: the exact derivatives at the corner (the limit tangents
    // along the two edges; root `uv` derivatives mapped through the patch axes).
    let tu = direction(&e0, axes[0]);
    let tv = direction(&e0, axes[1]);
    poles[at(0, 0)] = p;
    poles[at(1, 0)] = p;
    poles[at(0, 1)] = p;
    poles[at(1, 1)] = Point3::ZERO;
    let s0 = surface(ku, kv, nu, nv, poles.to_vec())?;
    // Edge handles: least squares against the exact boundary curves.
    let handle = |dir: Vec3, along_u: bool| -> f64 {
        let (mut num, mut den) = (0.0, 0.0);
        for k in 1..=FIT_SAMPLES {
            let x = h * k as f64 / FIT_SAMPLES as f64;
            let st = if along_u { [x, 0.0] } else { [0.0, x] };
            let c0 = s0.eval(st[0], st[1]);
            let w = b1(x / h);
            num += w * dir.dot(exact(st).point - c0);
            den += w * w;
        }
        let a = num / den;
        let fallback = (s0.eval(if along_u { h } else { 0.0 }, if along_u { 0.0 } else { h }) - p)
            .length()
            / 3.0;
        if a.is_finite() && a > 0.0 {
            a
        } else {
            fallback
        }
    };
    let au = handle(tu, true);
    let av = handle(tv, false);
    poles[at(1, 0)] = p + tu * au;
    poles[at(0, 1)] = p + tv * av;
    let s0 = surface(ku, kv, nu, nv, poles.to_vec())?;
    // Twist: least squares (3×3 normal equations).
    let mut ata = [[0.0; 3]; 3];
    let mut atb = [0.0; 3];
    let mut row = |a: Vec3, b: f64, w: f64| {
        let a = a.to_array();
        for r in 0..3 {
            for c in 0..3 {
                ata[r][c] += w * a[r] * a[c];
            }
            atb[r] += w * a[r] * b;
        }
    };
    let (wg, wn, wp) = match mode {
        ExtraordinaryMode::G1 => (W_G1, W_NORMAL, W_PARAM),
        ExtraordinaryMode::Approximate => (0.0, 0.0, 1.0),
    };
    if wg > 0.0 {
        for k in 1..=FIT_SAMPLES {
            let x = h * k as f64 / FIT_SAMPLES as f64;
            let w = b1(x / h);
            for along_u in [true, false] {
                let st = if along_u { [x, 0.0] } else { [0.0, x] };
                let Some(n) = normal(&exact(st)) else {
                    continue;
                };
                let d = s0.derivs(st[0], st[1], 1);
                let (tangent, cross) = if along_u {
                    (d.d[1][0], d.d[0][1])
                } else {
                    (d.d[0][1], d.d[1][0])
                };
                let tl = tangent.length();
                let m = if tl > 0.0 {
                    let t = tangent / tl;
                    n - t * n.dot(t)
                } else {
                    n
                };
                let ml = m.length();
                if ml < 1e-12 {
                    continue;
                }
                let m = m / ml;
                // (h/3)·∂cross = (h/3)·cross₀ + B₁(x/h)·twist (the twist's cross basis is
                // B₁(x/h)·3/h at the edge).
                row(m * w, -(h / 3.0) * m.dot(cross), wg);
            }
        }
    }
    for i in 0..FIT_SAMPLES / 2 {
        for j in 0..FIT_SAMPLES / 2 {
            let st = [
                h * (i as f64 + 0.5) / (FIT_SAMPLES / 2) as f64,
                h * (j as f64 + 0.5) / (FIT_SAMPLES / 2) as f64,
            ];
            let w = b1(st[0] / h) * b1(st[1] / h);
            let e = exact(st);
            let r = e.point - s0.eval(st[0], st[1]);
            if wn > 0.0
                && let Some(n) = normal(&e)
            {
                row(n * w, n.dot(r), wn);
            }
            row(Vec3::X * w, r.x, wp);
            row(Vec3::Y * w, r.y, wp);
            row(Vec3::Z * w, r.z, wp);
        }
    }
    let twist = solve3(ata, atb)
        .ok_or_else(|| SubdError::Degenerate("conversion: singular corner fit".into()))?;
    poles[at(1, 1)] = twist;
    Ok(())
}

/// Unit direction of the derivative of `e0` along the root-`uv` vector `axis`.
fn direction(e0: &SurfaceEval, axis: [f64; 2]) -> Vec3 {
    (e0.du * axis[0] + e0.dv * axis[1]).normalize_or_zero()
}

/// Solves a 3×3 system (Gaussian elimination with partial pivoting).
fn solve3(mut a: [[f64; 3]; 3], mut b: [f64; 3]) -> Option<Point3> {
    for c in 0..3 {
        let p = (c..3).max_by(|&x, &y| a[x][c].abs().total_cmp(&a[y][c].abs()))?;
        if a[p][c].abs() < 1e-300 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..3 {
            let f = a[r][c] / a[c][c];
            let pivot = a[c];
            for (x, y) in a[r][c..].iter_mut().zip(&pivot[c..]) {
                *x -= f * y;
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; 3];
    for r in (0..3).rev() {
        let s: f64 = (r + 1..3).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    x.iter()
        .all(|v| v.is_finite())
        .then(|| Point3::from_array(x))
}
