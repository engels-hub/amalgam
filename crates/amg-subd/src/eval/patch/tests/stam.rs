//! Test-only exact evaluation near an extraordinary vertex after Stam (1998), "Exact
//! evaluation of Catmull–Clark subdivision surfaces at arbitrary parameter values".
//!
//! Stam evaluates a face with one extraordinary vertex of valence `N` from its `2N + 8`
//! control points: `n` subdivision steps (`Aⁿ`, via the eigen decomposition) bring the
//! parameter into one of the three regular sub-patches of the `n`-th level, which is a
//! bicubic B-spline. This implementation applies the subdivision matrix step by step instead
//! of through its eigen decomposition (same result, written independently of the crate's
//! refinement code: the Catmull–Clark smooth rules on the labelled `2N + 8` points).

use amg_core::{Point3, Tolerance, Vec3};

use crate::eval::SurfaceEval;
use crate::{CageBuilder, FaceId, SubdCage, SubdOptions, VertId};

/// Vertex id of lattice point `(a, b)` of sector `s` in [`sector_disc`].
fn lattice(n: usize, k: usize, s: usize, a: usize, b: usize) -> u32 {
    let s = s % n;
    if a == 0 && b == 0 {
        return 0;
    }
    // Ray points: (a, 0) of sector s is on ray s; (0, b) of sector s is on ray s + 1.
    let ray = |r: usize, t: usize| (1 + (r % n) * k + (t - 1)) as u32;
    if b == 0 {
        return ray(s, a);
    }
    if a == 0 {
        return ray(s + 1, b);
    }
    (1 + n * k + s * k * k + (a - 1) * k + (b - 1)) as u32
}

/// A disc of `n` sectors around one extraordinary vertex, each sector a `k × k` quad grid
/// (`k ≥ 3` keeps the boundary out of the extraordinary faces' support), with a bumpy height.
/// The face at the vertex in sector `s` is `[centre, ray s, (1, 1), ray s + 1]`.
pub(super) fn sector_disc(n: usize, k: usize) -> SubdCage {
    use std::f64::consts::PI;
    let mut pos = vec![Point3::ZERO; 1 + n * k + n * k * k];
    let dir = |r: usize| {
        let a = 2.0 * PI * (r % n) as f64 / n as f64;
        Vec3::new(a.cos(), a.sin(), 0.0)
    };
    let height = |p: Vec3| {
        0.25 * (1.3 * p.x).sin() + 0.15 * (0.7 * p.y).cos() + 0.06 * p.x * p.y - 0.03 * p.x * p.x
    };
    for s in 0..n {
        for a in 0..=k {
            for b in 0..=k {
                let p = dir(s) * a as f64 + dir(s + 1) * b as f64;
                let id = lattice(n, k, s, a, b) as usize;
                pos[id] = Point3::new(p.x, p.y, height(p));
            }
        }
    }
    let mut bld = CageBuilder::new(SubdOptions::default());
    for p in &pos {
        bld.vertex(*p);
    }
    for s in 0..n {
        for a in 0..k {
            for b in 0..k {
                let f = [
                    lattice(n, k, s, a, b),
                    lattice(n, k, s, a + 1, b),
                    lattice(n, k, s, a + 1, b + 1),
                    lattice(n, k, s, a, b + 1),
                ];
                bld.face(&f.map(VertId)).expect("face");
            }
        }
    }
    bld.finish(&Tolerance::DEFAULT).expect("sector disc")
}

/// The face at the extraordinary vertex in sector `s` (faces are added sector by sector,
/// `a`-major, so it is the first face of the sector).
pub(super) fn ev_face(_n: usize, k: usize, s: usize) -> FaceId {
    FaceId((s * k * k) as u32)
}

/// The `2N + 8` control points of the face at the extraordinary vertex: centre `c`, ring
/// `e[i]`, `f[i]`, and the seven points of the regular corner (grid names `Pij` with the
/// extraordinary vertex at `P11`).
#[derive(Clone, Debug)]
pub(super) struct State {
    c: Point3,
    e: Vec<Point3>,
    f: Vec<Point3>,
    x31: Point3,
    x32: Point3,
    x33: Point3,
    x23: Point3,
    x13: Point3,
    x30: Point3,
    x03: Point3,
}

fn bspline(g: &[[Point3; 4]; 4], s: f64, t: f64) -> (Point3, Vec3, Vec3) {
    let b = |t: f64| {
        let u = 1.0 - t;
        (
            [
                u * u * u / 6.0,
                (3.0 * t * t * t - 6.0 * t * t + 4.0) / 6.0,
                (-3.0 * t * t * t + 3.0 * t * t + 3.0 * t + 1.0) / 6.0,
                t * t * t / 6.0,
            ],
            [
                -u * u / 2.0,
                (3.0 * t * t - 4.0 * t) / 2.0,
                (-3.0 * t * t + 2.0 * t + 1.0) / 2.0,
                t * t / 2.0,
            ],
        )
    };
    let (bs, ds) = b(s);
    let (bt, dt) = b(t);
    let mut p = Point3::ZERO;
    let mut du = Vec3::ZERO;
    let mut dv = Vec3::ZERO;
    for i in 0..4 {
        for j in 0..4 {
            p += g[i][j] * (bs[i] * bt[j]);
            du += g[i][j] * (ds[i] * bt[j]);
            dv += g[i][j] * (bs[i] * dt[j]);
        }
    }
    (p, du, dv)
}

impl State {
    pub fn for_sector(cage: &SubdCage, n: usize, k: usize, s: usize) -> State {
        let p = |sec: usize, a: usize, b: usize| cage.position(VertId(lattice(n, k, sec, a, b)));
        let sm = s + n - 1;
        State {
            c: p(s, 0, 0),
            e: (0..n).map(|i| p(s + i, 1, 0)).collect(),
            f: (0..n).map(|i| p(s + i, 1, 1)).collect(),
            x31: p(s, 2, 0),
            x32: p(s, 2, 1),
            x33: p(s, 2, 2),
            x23: p(s, 1, 2),
            x13: p(s, 0, 2),
            x30: p(sm, 1, 2),
            x03: p(s + 1, 2, 1),
        }
    }

    /// One Catmull–Clark step: the child state at the extraordinary corner and the 4×4
    /// grids of the three regular children `A` (u ≥ ½, v < ½), `B` (both ≥ ½), `C`.
    fn step(&self) -> (State, [[[Point3; 4]; 4]; 3]) {
        let n = self.e.len();
        let nf = n as f64;
        let (c, e, f) = (self.c, &self.e, &self.f);
        let fp: Vec<Point3> = (0..n)
            .map(|i| (c + e[i] + f[i] + e[(i + 1) % n]) / 4.0)
            .collect();
        let last = n - 1;
        let fq = fp[0];
        let fs1 = fp[1 % n];
        let fsl = fp[last];
        let f_right = (e[0] + self.x31 + self.x32 + f[0]) / 4.0;
        let f_tr = (f[0] + self.x32 + self.x33 + self.x23) / 4.0;
        let f_top = (e[1] + f[0] + self.x23 + self.x13) / 4.0;
        let f_br = (e[0] + f[last] + self.x30 + self.x31) / 4.0;
        let f_tl = (e[1] + self.x13 + self.x03 + f[1 % n]) / 4.0;
        let cn = c * ((nf - 2.0) / nf)
            + (e.iter().copied().sum::<Point3>() + fp.iter().copied().sum::<Point3>()) / (nf * nf);
        let en: Vec<Point3> = (0..n)
            .map(|i| (c + e[i] + fp[(i + n - 1) % n] + fp[i]) / 4.0)
            .collect();
        let vp_e0 = e[0] / 2.0
            + (c + f[0] + self.x31 + f[last]) / 16.0
            + (fq + f_right + f_br + fsl) / 16.0;
        let vp_e1 =
            e[1] / 2.0 + (c + f[0] + self.x13 + f[1 % n]) / 16.0 + (fq + f_top + f_tl + fs1) / 16.0;
        let vp_f0 = f[0] / 2.0
            + (e[0] + self.x32 + self.x23 + e[1]) / 16.0
            + (fq + f_right + f_tr + f_top) / 16.0;
        let ep = |a: Point3, b: Point3, f1: Point3, f2: Point3| (a + b + f1 + f2) / 4.0;
        let e_e0f0 = ep(e[0], f[0], fq, f_right);
        let e_e1f0 = ep(e[1], f[0], fq, f_top);
        let e_e0x31 = ep(e[0], self.x31, f_right, f_br);
        let e_f0x32 = ep(f[0], self.x32, f_right, f_tr);
        let e_f0x23 = ep(f[0], self.x23, f_tr, f_top);
        let e_e1x13 = ep(e[1], self.x13, f_top, f_tl);
        let e_e0fl = ep(e[0], f[last], fsl, f_br);
        let e_e1f1 = ep(e[1], f[1 % n], fs1, f_tl);
        // Child points by parent-grid coordinate (x, y), extraordinary vertex at (0, 0).
        let at = |x2: i32, y2: i32| -> Point3 {
            match (x2, y2) {
                (0, 0) => cn,
                (2, 0) => vp_e0,
                (0, 2) => vp_e1,
                (2, 2) => vp_f0,
                (1, 0) => en[0],
                (0, 1) => en[1 % n],
                (2, 1) => e_e0f0,
                (1, 2) => e_e1f0,
                (3, 0) => e_e0x31,
                (3, 2) => e_f0x32,
                (2, 3) => e_f0x23,
                (0, 3) => e_e1x13,
                (2, -1) => e_e0fl,
                (-1, 2) => e_e1f1,
                (0, -1) => en[last],
                (-1, 0) => en[2 % n],
                (1, 1) => fq,
                (3, 1) => f_right,
                (3, 3) => f_tr,
                (1, 3) => f_top,
                (1, -1) => fsl,
                (3, -1) => f_br,
                (-1, 1) => fs1,
                (-1, 3) => f_tl,
                _ => unreachable!("child point ({x2}, {y2})"),
            }
        };
        let grid = |x0: i32, y0: i32| -> [[Point3; 4]; 4] {
            std::array::from_fn(|i| std::array::from_fn(|j| at(x0 + i as i32, y0 + j as i32)))
        };
        // Grids in half-units: A has corner (1, 0) → grid origin (0, −1).
        let grids = [grid(0, -1), grid(0, 0), grid(-1, 0)];
        let child = State {
            c: cn,
            e: en,
            f: fp.clone(),
            x31: vp_e0,
            x32: e_e0f0,
            x33: vp_f0,
            x23: e_e1f0,
            x13: vp_e1,
            x30: e_e0fl,
            x03: e_e1f1,
        };
        (child, grids)
    }

    /// Exact limit point and first derivatives at `(u, v) ≠ (0, 0)` of the face.
    pub fn eval(&self, u: f64, v: f64) -> SurfaceEval {
        assert!(u > 0.0 || v > 0.0);
        let mut st = self.clone();
        let (mut u, mut v) = (u, v);
        let mut scale = 2.0;
        loop {
            let (child, grids) = st.step();
            if u >= 0.5 || v >= 0.5 {
                let (g, s, t) = if v < 0.5 {
                    (&grids[0], 2.0 * u - 1.0, 2.0 * v)
                } else if u >= 0.5 {
                    (&grids[1], 2.0 * u - 1.0, 2.0 * v - 1.0)
                } else {
                    (&grids[2], 2.0 * u, 2.0 * v - 1.0)
                };
                let (p, du, dv) = bspline(g, s, t);
                return SurfaceEval {
                    point: p,
                    du: du * scale,
                    dv: dv * scale,
                    duu: Vec3::ZERO,
                    duv: Vec3::ZERO,
                    dvv: Vec3::ZERO,
                };
            }
            st = child;
            u *= 2.0;
            v *= 2.0;
            scale *= 2.0;
        }
    }
}
