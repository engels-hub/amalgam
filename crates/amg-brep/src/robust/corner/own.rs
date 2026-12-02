//! Our own N-sided G1 patch (S20 KH-19, Open question 2 candidate).
//!
//! The hole's N sides (boundary curves `C_k`, `t ∈ [0, 1]`, with the tangent plane of the face
//! across each) are filled by N quads around a centre point `Z` (the "central split" of
//! N-sided patches):
//!
//! - every side is cut at its middle `M_k`; an internal cubic `I_k` runs from `M_k` (leaving
//!   along the side's inward cross direction `D_k`) to `Z` (arriving in the centre's tangent
//!   plane, normal `n_Z` = the mean of the side normals). The arrivals are spread evenly
//!   around `n_Z` (or, a [`Variant`], taken from the midpoints' directions);
//! - quad `k` is bounded by the second half of side `k − 1`, the first half of side `k`, `I_k`
//!   and `I_{k−1}`. Each boundary carries a cross-derivative ribbon that lies in the tangent
//!   plane there: the support face's on an outer side, a plane field turning from the
//!   support's normal (to first order at `M_k`) to `n_Z` along an internal curve (the same
//!   field for both quads that share it, so they meet G1). Ribbons interpolate their corner
//!   vectors in a frame of the curve tangent and the in-plane normal to it, by cubic blends
//!   whose end slopes give each quad corner one twist (the mean of what the two ribbons there
//!   give; or, a [`Variant`], Gregory's two twists);
//! - each quad is the bicubically blended Coons patch of its four curves and ribbons with
//!   Gregory's rational twists, which interpolates every curve and every ribbon exactly (G1 to
//!   the support faces and between the quads);
//! - each quad is sampled on a `(GRID + 1)²` Chebyshev–Lobatto grid and interpolated by a
//!   bicubic B-spline (amg-nurbs global interpolation with the ribbons as end derivatives:
//!   rows, the two derivative rows, then columns of the poles), which becomes one face.
//!
//! The splines' continuity is checked on the splines ([`SELF_CHECK_G1_DEG`]); the first
//! [`Variant`] that passes is used, else the best. The faces' boundaries interpolate the hole's
//! edges at the grid points; the sewing joins them, and [`super::continuity`] measures the
//! result.

use std::f64::consts::TAU;

use amg_core::{Point3, Vec3};
use amg_jobs::JobCtx;
use amg_nurbs::fit::{EndDerivs, InterpOpts, Parametrization, interpolate};
use amg_nurbs::{Grid, NurbsCurve3, NurbsSurface3};

use super::{CornerSpec, Side, failed};
use crate::error::KResult;
use crate::geom::{FaceBounds, Surface};
use crate::kernel::BrepKernel;
use crate::shape::{FaceId, Shape, SubKind};

/// Grid intervals per quad direction.
const GRID: usize = 32;
/// Finite-difference step for ribbon derivatives (normalised parameters).
const FD: f64 = 1e-5;
/// How far the centre is pushed along the sides' cross directions, relative to their distance
/// to the midpoints' centroid (0.6 reproduces a sphere octant within 2 %).
const CENTRE_PUSH: f64 = 0.6;
/// The face tolerance passed to `make_face`, mm.
const FACE_TOL: f64 = 1e-7;
/// Samples per quad side in the patch's own spline check.
const SELF_CHECK: usize = 64;
/// The spline check's bound, below [`super::MAX_G1_DEG`] for the sewn result's margin, degrees.
const SELF_CHECK_G1_DEG: f64 = 0.4;

/// How the internal curves arrive at the centre and how the quads' corner twists are chosen.
#[derive(Clone, Copy, Debug)]
struct Variant {
    /// Arrivals spread evenly around the centre (else: from the side midpoints).
    even: bool,
    /// One twist per quad corner, imposed on both ribbons (else: Gregory's two twists).
    compatible: bool,
}

/// The variants in the order tried; the first whose splines pass the own check is used, else
/// the best.
const VARIANTS: [Variant; 4] = [
    Variant {
        even: true,
        compatible: true,
    },
    Variant {
        even: true,
        compatible: false,
    },
    Variant {
        even: false,
        compatible: true,
    },
    Variant {
        even: false,
        compatible: false,
    },
];

/// The step (internal-curve parameter) for the support normal's slope at a side's middle.
const FIELD_STEP: f64 = 1e-4;

/// The tangent plane of a support face.
#[derive(Clone, Debug)]
enum Support {
    Plane(Vec3),
    Cylinder { origin: Point3, axis: Vec3 },
    Sphere { centre: Point3 },
    Face(FaceId),
}

impl Support {
    fn of(s: &Shape, f: FaceId) -> Support {
        match s.surface(f) {
            Surface::Plane(p) => Support::Plane(p.normal.get()),
            Surface::Cylinder { frame, .. } => Support::Cylinder {
                origin: frame.origin,
                axis: frame.normal.get(),
            },
            Surface::Sphere { frame, .. } => Support::Sphere {
                centre: frame.origin,
            },
            _ => Support::Face(f),
        }
    }

    /// A unit normal at `p` (either orientation).
    fn normal(&self, k: &dyn BrepKernel, s: &Shape, p: Point3) -> KResult<Vec3> {
        Ok(match self {
            Support::Plane(n) => *n,
            Support::Cylinder { origin, axis } => {
                let w = p - *origin;
                (w - *axis * w.dot(*axis)).normalize()
            }
            Support::Sphere { centre } => (p - *centre).normalize(),
            Support::Face(f) => {
                let (uv, _) = k.project_point_on_face(s, *f, p)?;
                k.eval_surface(s, *f, uv)?.normal.get()
            }
        })
    }
}

/// One side of the hole on `t ∈ [0, 1]`, in loop order.
struct SideCurve {
    curve: NurbsCurve3,
    t0: f64,
    t1: f64,
    support: Support,
}

impl SideCurve {
    fn param(&self, t: f64) -> f64 {
        self.t0 + (self.t1 - self.t0) * t
    }

    fn at(&self, t: f64) -> Point3 {
        self.curve.eval(self.param(t))
    }

    /// `dC/dt`.
    fn der(&self, t: f64) -> Vec3 {
        let d = self.curve.derivs(self.param(t), 1);
        d[1] * (self.t1 - self.t0)
    }
}

/// Cubic Hermite basis: `H0, H1` (values at 0, 1), `H2, H3` (derivatives at 0, 1).
fn hermite(t: f64) -> [f64; 4] {
    let (t2, t3) = (t * t, t * t * t);
    [
        2.0 * t3 - 3.0 * t2 + 1.0,
        -2.0 * t3 + 3.0 * t2,
        t3 - 2.0 * t2 + t,
        t3 - t2,
    ]
}

/// Cubic Hermite curve value and derivative.
fn hermite_curve(p0: Point3, p1: Point3, d0: Vec3, d1: Vec3, t: f64) -> (Point3, Vec3) {
    let h = hermite(t);
    let t2 = t * t;
    let dh = [
        6.0 * t2 - 6.0 * t,
        -6.0 * t2 + 6.0 * t,
        3.0 * t2 - 4.0 * t + 1.0,
        3.0 * t2 - 2.0 * t,
    ];
    (
        p0 * h[0] + p1 * h[1] + d0 * h[2] + d1 * h[3],
        p0 * dh[0] + p1 * dh[1] + d0 * dh[2] + d1 * dh[3],
    )
}

/// A curve with a tangent-plane field along it: the ribbon interpolates `start` and `end` (the
/// corner vectors) by their components in the frame (unit tangent, in-plane normal), plus the
/// linearly fading residual that is not in the plane (round-off at G1 corners). The components
/// run along cubic Hermite blends; [`Ribbon::with_twists`] sets their end slopes so the
/// ribbon's derivatives at its ends are prescribed twists.
struct Ribbon<'a> {
    /// Point, tangent and unit plane normal at a parameter.
    frame: &'a dyn Fn(f64) -> (Point3, Vec3, Vec3),
    start: Vec3,
    end: Vec3,
    coef: [[f64; 2]; 2],
    /// `d/dt` of the components at the ends.
    slope: [[f64; 2]; 2],
    residual: [Vec3; 2],
}

/// The unit tangent and in-plane normal of a frame.
fn axes(frame: &dyn Fn(f64) -> (Point3, Vec3, Vec3), t: f64) -> (Vec3, Vec3) {
    let (_, tan, n) = frame(t);
    let tu = tan.normalize();
    (tu, n.cross(tu).normalize())
}

impl<'a> Ribbon<'a> {
    fn new(frame: &'a dyn Fn(f64) -> (Point3, Vec3, Vec3), start: Vec3, end: Vec3) -> Self {
        let split = |t: f64, v: Vec3| {
            let (tu, side) = axes(frame, t);
            let c = [v.dot(tu), v.dot(side)];
            (c, v - tu * c[0] - side * c[1])
        };
        let (c0, r0) = split(0.0, start);
        let (c1, r1) = split(1.0, end);
        let lin = [c1[0] - c0[0], c1[1] - c0[1]];
        Ribbon {
            frame,
            start,
            end,
            coef: [c0, c1],
            slope: [lin, lin],
            residual: [r0, r1],
        }
    }

    /// The ribbon with its derivative's in-plane part at `t = 0` and `t = 1` set to the twists'
    /// (the part along the plane normal follows from the field's turning).
    fn with_twists(mut self, t0: Vec3, t1: Vec3) -> Self {
        let dres = self.residual[1] - self.residual[0];
        for (end, (t, twist)) in [(0.0, t0), (1.0, t1)].into_iter().enumerate() {
            let (tu, side) = axes(self.frame, t);
            let h = if t < 0.5 { FD } else { -FD };
            let (tu2, side2) = axes(self.frame, t + h);
            let (dtu, dside) = ((tu2 - tu) / h, (side2 - side) / h);
            let c = self.coef[end];
            let rest = twist - dtu * c[0] - dside * c[1] - dres;
            self.slope[end] = [rest.dot(tu), rest.dot(side)];
        }
        self
    }

    fn at(&self, t: f64) -> Vec3 {
        if t <= 0.0 {
            return self.start;
        }
        if t >= 1.0 {
            return self.end;
        }
        let (tu, side) = axes(self.frame, t);
        let h = hermite(t);
        let blend = |i: usize| {
            self.coef[0][i] * h[0]
                + self.coef[1][i] * h[1]
                + self.slope[0][i] * h[2]
                + self.slope[1][i] * h[3]
        };
        tu * blend(0) + side * blend(1) + self.residual[0] * (1.0 - t) + self.residual[1] * t
    }

    fn der(&self, t: f64) -> Vec3 {
        if t < 0.5 {
            (self.at(t + FD) - self.at(t)) / FD
        } else {
            (self.at(t) - self.at(t - FD)) / FD
        }
    }
}

/// The faces of the own patch over the hole `sides` of `s` (module docs).
///
/// # Errors
/// `OpFailed` (`corner patch: …`) for a degenerate hole, interpolation or face failures;
/// kernel query errors; `Cancelled`.
#[allow(
    clippy::too_many_lines,
    reason = "the central split, the quads and their faces in one pass"
)]
pub(crate) fn patch(
    k: &dyn BrepKernel,
    s: &Shape,
    sides: &[Side],
    _spec: &CornerSpec,
    ctx: &JobCtx,
) -> KResult<Vec<Shape>> {
    let n = sides.len();
    if n < 3 {
        return Err(failed("a hole needs at least three sides"));
    }
    // Sides as oriented curves.
    let mut curves = Vec::with_capacity(n);
    for side in sides {
        let c = crate::nurbs_conv::edge_to_nurbs(s, side.edge)?;
        let (a, b) = c.domain();
        let from = s.vertex_point(side.from);
        let (t0, t1) = if (c.eval(a) - from).length() <= (c.eval(b) - from).length() {
            (a, b)
        } else {
            (b, a)
        };
        curves.push(SideCurve {
            curve: c,
            t0,
            t1,
            support: Support::of(s, side.support),
        });
    }
    // The loop's Newell normal orients every normal.
    let mut newell = Vec3::ZERO;
    let ring: Vec<Point3> = curves
        .iter()
        .flat_map(|c| (0..8).map(move |i| c.at(f64::from(i) / 8.0)))
        .collect();
    for i in 0..ring.len() {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        newell += a.cross(b);
    }
    let h = newell.normalize_or_zero();
    if h == Vec3::ZERO {
        return Err(failed("the hole has no area"));
    }
    // Per side: unit normal (oriented along h at the middle, then continuously).
    let mid_normal: Vec<Vec3> = curves
        .iter()
        .map(|c| {
            let nn = c.support.normal(k, s, c.at(0.5))?;
            Ok(if nn.dot(h) < 0.0 { -nn } else { nn })
        })
        .collect::<KResult<_>>()?;
    let normal_at = |kk: usize, t: f64| -> KResult<Vec3> {
        let c = &curves[kk];
        let nn = c.support.normal(k, s, c.at(t))?;
        Ok(if nn.dot(mid_normal[kk]) < 0.0 {
            -nn
        } else {
            nn
        })
    };
    // Inward cross direction: left of the loop about h.
    let cross_at = |kk: usize, t: f64| -> KResult<Vec3> {
        let nn = normal_at(kk, t)?;
        Ok(nn.cross(curves[kk].der(t)).normalize())
    };
    // Midpoints, centre, centre normal.
    let mids: Vec<Point3> = curves.iter().map(|c| c.at(0.5)).collect();
    #[allow(clippy::cast_precision_loss, reason = "a few sides")]
    let g = mids.iter().fold(Vec3::ZERO, |a, m| a + *m) / (n as f64);
    let mut z = Vec3::ZERO;
    for (kk, &m) in mids.iter().enumerate() {
        let d = cross_at(kk, 0.5)?;
        z += m + d * (CENTRE_PUSH * (g - m).length());
    }
    #[allow(clippy::cast_precision_loss, reason = "a few sides")]
    let z = z / (n as f64);
    let nz = mid_normal
        .iter()
        .fold(Vec3::ZERO, |a, m| a + *m)
        .normalize_or_zero();
    if nz == Vec3::ZERO {
        return Err(failed("the hole's normals cancel"));
    }
    // Internal curves M_k → Z.
    struct Internal {
        m: Point3,
        d0: Vec3,
        d1: Vec3,
        n0: Vec3,
    }
    // Arrival directions at Z: the directions from the midpoints, in the centre plane, then
    // spread evenly around n_Z (keeping their mean turn), so every quad's corner at Z opens
    // 2π/N and none is thin.
    let mut flats = Vec::with_capacity(n);
    for &m in &mids {
        let to = z - m;
        if to.length() <= 1e-9 {
            return Err(failed("the hole's centre is on a side"));
        }
        let flat = (to - nz * to.dot(nz)).normalize_or_zero();
        if flat == Vec3::ZERO {
            return Err(failed(
                "an internal curve would arrive normal to the centre plane",
            ));
        }
        flats.push(flat);
    }
    let ex = flats[0];
    // The loop may turn either way about n_Z: measure the angles in its own sense.
    let ey = {
        let ey = nz.cross(ex);
        let sense: f64 = (0..n)
            .map(|kk| {
                let (a, b) = (flats[kk], flats[(kk + 1) % n]);
                a.cross(b).dot(nz).atan2(a.dot(b))
            })
            .sum();
        if sense < 0.0 { -ey } else { ey }
    };
    #[allow(clippy::cast_precision_loss, reason = "a few sides")]
    let step = TAU / n as f64;
    let mut turn = 0.0;
    let mut prev = 0.0;
    let mut offset = 0.0;
    let mut natural = Vec::with_capacity(n);
    for (kk, f) in flats.iter().enumerate() {
        let mut a = f.dot(ey).atan2(f.dot(ex));
        if kk == 0 {
            a = 0.0;
        } else if a < 0.0 {
            a += TAU;
        }
        if kk > 0 && a <= prev {
            return Err(failed("the internal curves do not turn around the centre"));
        }
        prev = a;
        natural.push(a);
        #[allow(clippy::cast_precision_loss, reason = "a few sides")]
        let even = step * kk as f64;
        offset += a - even;
        turn = a;
    }
    if turn >= TAU {
        return Err(failed(
            "the internal curves turn more than once around the centre",
        ));
    }
    #[allow(clippy::cast_precision_loss, reason = "a few sides")]
    let offset = offset / n as f64;
    // One variant of the internal curves and twists: its quads as bicubic B-splines, and the
    // worst normal angle along their boundaries (to the support faces and between the quads),
    // measured on the splines.
    let attempt = |v: Variant| -> KResult<(Vec<NurbsSurface3>, f64)> {
        let mut internals = Vec::with_capacity(n);
        for kk in 0..n {
            let m = mids[kk];
            let len = (z - m).length();
            #[allow(clippy::cast_precision_loss, reason = "a few sides")]
            let a = if v.even {
                offset + step * kk as f64
            } else {
                natural[kk]
            };
            let flat = ex * a.cos() + ey * a.sin();
            internals.push(Internal {
                m,
                d0: cross_at(kk, 0.5)? * len,
                d1: flat * len,
                n0: mid_normal[kk],
            });
        }
        // The plane field along I_k: the support's normal to first order at M_k (so the quads'
        // twists there agree with the side's ribbon), blended into n_Z with a smoothstep. The
        // support itself is not followed into the hole: a cylinder's normal turns fast near its
        // axis, which a bicubic fit cannot follow.
        let mut slopes: Vec<Vec3> = Vec::with_capacity(n);
        for (kk, i) in internals.iter().enumerate() {
            let (p, _) = hermite_curve(i.m, z, i.d0, i.d1, FIELD_STEP);
            let ns = curves[kk].support.normal(k, s, p)?;
            let ns = if ns.dot(i.n0) < 0.0 { -ns } else { ns };
            slopes.push((ns - i.n0) / FIELD_STEP);
        }
        let inner = |kk: usize, t: f64| -> (Point3, Vec3, Vec3) {
            let i = &internals[kk];
            let (p, d) = hermite_curve(i.m, z, i.d0, i.d1, t);
            let tu = d.normalize_or_zero();
            let ns = (i.n0 + slopes[kk] * t).normalize_or_zero();
            let w = t * t * (3.0 - 2.0 * t);
            let blend = (ns * (1.0 - w) + nz * w).normalize_or_zero();
            let nn = (blend - tu * blend.dot(tu)).normalize_or_zero();
            (p, d, nn)
        };
        // Outer frames (point, tangent, normal) per side, on the side's own parameter.
        let outer = |kk: usize, t: f64| -> (Point3, Vec3, Vec3) {
            let c = &curves[kk];
            let nn = normal_at(kk, t).unwrap_or(mid_normal[kk]);
            (c.at(t), c.der(t), nn)
        };

        let mut surfs = Vec::with_capacity(n);
        for kk in 0..n {
            ctx.checkpoint()?;
            let km = (kk + n - 1) % n;
            // Boundary frames on the quad's own parameters.
            let f0 = |u: f64| {
                let (p, d, nn) = outer(kk, 0.5 * u);
                (p, d * 0.5, nn)
            };
            let f1 = |v: f64| {
                let (p, d, nn) = outer(km, 1.0 - 0.5 * v);
                (p, d * -0.5, nn)
            };
            let f2 = |v: f64| inner(kk, v);
            let f3 = |u: f64| inner(km, u);
            // Corner vectors.
            let b0d = |u: f64| f0(u).1; // ∂u along v = 0
            let b1d = |v: f64| f1(v).1; // ∂v along u = 0
            let b2d = |v: f64| f2(v).1; // ∂v along u = 1
            let b3d = |u: f64| f3(u).1; // ∂u along v = 1
            let r0 = Ribbon::new(&f0, b1d(0.0), b2d(0.0)); // Sv(u, 0)
            let r1 = Ribbon::new(&f1, b0d(0.0), b3d(0.0)); // Su(0, v)
            let r2 = Ribbon::new(&f2, b0d(1.0), b3d(1.0)); // Su(1, v)
            let r3 = Ribbon::new(&f3, b1d(1.0), b2d(1.0)); // Sv(u, 1)
            // One twist per corner, the mean of what the two ribbons there give, imposed on both:
            // the corners become compatible (up to the fields' turning), so a tensor spline can
            // follow the patch there.
            let tw0 = [
                [
                    (r1.der(0.0) + r0.der(0.0)) * 0.5,
                    (r1.der(1.0) + r3.der(0.0)) * 0.5,
                ],
                [
                    (r2.der(0.0) + r0.der(1.0)) * 0.5,
                    (r2.der(1.0) + r3.der(1.0)) * 0.5,
                ],
            ];
            let (r0, r1, r2, r3) = if v.compatible {
                (
                    r0.with_twists(tw0[0][0], tw0[1][0]),
                    r1.with_twists(tw0[0][0], tw0[0][1]),
                    r2.with_twists(tw0[1][0], tw0[1][1]),
                    r3.with_twists(tw0[0][1], tw0[1][1]),
                )
            } else {
                (r0, r1, r2, r3)
            };
            // Twist candidates per corner: from the u-sides (∂v Su) and the v-sides (∂u Sv).
            let x = [[r1.der(0.0), r1.der(1.0)], [r2.der(0.0), r2.der(1.0)]]; // [a][b]
            let y = [[r0.der(0.0), r3.der(0.0)], [r0.der(1.0), r3.der(1.0)]]; // [a][b]
            let corner = [[f0(0.0).0, f1(1.0).0], [f0(1.0).0, f2(1.0).0]];
            let su = [[r1.at(0.0), r1.at(1.0)], [r2.at(0.0), r2.at(1.0)]];
            let sv = [[r0.at(0.0), r3.at(0.0)], [r0.at(1.0), r3.at(1.0)]];
            let eval = |u: f64, v: f64| -> Point3 {
                let hu = hermite(u);
                let hv = hermite(v);
                let pu = f1(v).0 * hu[0] + f2(v).0 * hu[1] + r1.at(v) * hu[2] + r2.at(v) * hu[3];
                let pv = f0(u).0 * hv[0] + f3(u).0 * hv[1] + r0.at(u) * hv[2] + r3.at(u) * hv[3];
                let twist = |a: usize, b: usize| {
                    let du = if a == 0 { u } else { 1.0 - u };
                    let dv = if b == 0 { v } else { 1.0 - v };
                    if du + dv <= 1e-14 {
                        (x[a][b] + y[a][b]) * 0.5
                    } else {
                        (x[a][b] * du + y[a][b] * dv) / (du + dv)
                    }
                };
                // Row a: [S(a,0), S(a,1), Sv(a,0), Sv(a,1)] for a ∈ {0, 1}; rows 2–3: Su and twists.
                let m = [
                    [corner[0][0], corner[0][1], sv[0][0], sv[0][1]],
                    [corner[1][0], corner[1][1], sv[1][0], sv[1][1]],
                    [su[0][0], su[0][1], twist(0, 0), twist(0, 1)],
                    [su[1][0], su[1][1], twist(1, 0), twist(1, 1)],
                ];
                let mut puv = Vec3::ZERO;
                for (i, row) in m.iter().enumerate() {
                    for (j, val) in row.iter().enumerate() {
                        puv += *val * (hu[i] * hv[j]);
                    }
                }
                pu + pv - puv
            };
            // Chebyshev–Lobatto parameters: dense at the corners, where the two sides' twists
            // differ (the tensor spline has one twist per corner; Gregory's patch has two).
            #[allow(clippy::cast_precision_loss, reason = "GRID is small")]
            let params: Vec<f64> = (0..=GRID)
                .map(|i| 0.5 * (1.0 - (std::f64::consts::PI * i as f64 / GRID as f64).cos()))
                .collect();
            // One twist per corner: the mean of the two sides'.
            let tw = |a: usize, b: usize| (x[a][b] + y[a][b]) * 0.5;
            let interp = |pts: &[Point3], d0: Vec3, d1: Vec3| -> KResult<NurbsCurve3> {
                let opts = InterpOpts {
                    degree: 3,
                    parametrization: Parametrization::Uniform,
                    params: Some(params.clone()),
                    ends: EndDerivs {
                        start: Some(d0),
                        end: Some(d1),
                        ..EndDerivs::default()
                    },
                    closed: false,
                };
                interpolate(pts, &opts).map_err(|e| failed(format!("{e}")))
            };
            // Rows at fixed v (ends: the u-sides' ribbons), the two v-sides' ribbons as derivative
            // rows (ends: their own derivatives), then columns of the rows' poles (ends: the
            // derivative rows' poles). The surface then matches every ribbon at the grid points.
            let mut rows: Vec<NurbsCurve3> = Vec::with_capacity(GRID + 1);
            for &v in &params {
                let pts: Vec<Point3> = params.iter().map(|&u| eval(u, v)).collect();
                if pts.iter().any(|p| !p.is_finite()) {
                    return Err(failed("the own patch is not finite"));
                }
                rows.push(interp(&pts, r1.at(v), r2.at(v))?);
            }
            let r0s: Vec<Vec3> = params.iter().map(|&u| r0.at(u)).collect();
            let r3s: Vec<Vec3> = params.iter().map(|&u| r3.at(u)).collect();
            let d0 = interp(&r0s, tw(0, 0), tw(1, 0))?;
            let d1 = interp(&r3s, tw(0, 1), tw(1, 1))?;
            let ku = rows[0].knots().clone();
            let npu = rows[0].poles().len();
            if d0.poles().len() != npu || d1.poles().len() != npu || d0.knots() != &ku {
                return Err(failed(
                    "the own patch's derivative rows do not match its rows",
                ));
            }
            let mut cols: Vec<NurbsCurve3> = Vec::with_capacity(npu);
            for i in 0..npu {
                let pts: Vec<Point3> = rows.iter().map(|r| r.poles()[i]).collect();
                cols.push(interp(&pts, d0.poles()[i], d1.poles()[i])?);
            }
            let kv = cols[0].knots().clone();
            let npv = cols[0].poles().len();
            let mut data = Vec::with_capacity(npu * npv);
            for c in &cols {
                data.extend_from_slice(c.poles());
            }
            let grid = Grid::new(npu, npv, data).map_err(|e| failed(format!("{e}")))?;
            let surf = NurbsSurface3::new([3, 3], [ku, kv], grid, None)
                .map_err(|e| failed(format!("{e}")))?;
            surfs.push(surf);
        }
        // The splines' own continuity: the outer sides against the support normals, the
        // internal curves between neighbouring quads (signed: a folded quad shows as 180°).
        let tol = amg_core::Tolerance::DEFAULT;
        let angle = |a: Option<amg_core::Dir3>, b: Vec3, signed: bool| {
            a.map_or(180.0, |a| {
                let c = a.get().dot(b);
                (if signed { c } else { c.abs() })
                    .clamp(-1.0, 1.0)
                    .acos()
                    .to_degrees()
            })
        };
        let mut worst = 0.0_f64;
        for kk in 0..n {
            let km = (kk + n - 1) % n;
            let next = (kk + 1) % n;
            for i in 1..SELF_CHECK {
                #[allow(clippy::cast_precision_loss, reason = "a few samples")]
                let t = i as f64 / SELF_CHECK as f64;
                let a = surfs[kk].normal(t, 0.0, &tol);
                worst = worst.max(angle(a, outer(kk, 0.5 * t).2, false));
                let b = surfs[kk].normal(0.0, t, &tol);
                worst = worst.max(angle(b, outer(km, 1.0 - 0.5 * t).2, false));
                let here = surfs[kk].normal(1.0, t, &tol);
                let there = surfs[next].normal(t, 1.0, &tol);
                if let Some(there) = there {
                    worst = worst.max(angle(here, there.get(), true));
                } else {
                    worst = 180.0;
                }
            }
        }
        Ok((surfs, worst))
    };
    let mut best: Option<(Vec<NurbsSurface3>, f64)> = None;
    for v in VARIANTS {
        let (surfs, worst) = match attempt(v) {
            Ok(r) => r,
            Err(e) if matches!(e, crate::error::KernelError::Cancelled) => return Err(e),
            Err(e) => {
                tracing::debug!("own patch {v:?}: {e}");
                continue;
            }
        };
        tracing::debug!("own patch {v:?}: worst spline angle {worst:.4}°");
        let done = worst <= SELF_CHECK_G1_DEG;
        if best.as_ref().is_none_or(|b| worst < b.1) {
            best = Some((surfs, worst));
        }
        if done {
            break;
        }
    }
    let (surfs, _) = best.ok_or_else(|| failed("no own-patch variant could be built"))?;
    let mut faces = Vec::with_capacity(n);
    for surf in &surfs {
        let face = crate::nurbs_conv::nurbs_face(k, surf, &FaceBounds::Natural, FACE_TOL)?;
        faces.push(face.face);
    }
    // A sanity check that the quads did not fold: every quad face has some area.
    for f in &faces {
        if f.count(SubKind::Face) != 1 || f.face_area(FaceId(0)) <= 0.0 {
            return Err(failed("an own-patch quad has no area"));
        }
    }
    Ok(faces)
}
