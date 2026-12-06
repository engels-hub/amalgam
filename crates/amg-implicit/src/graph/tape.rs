//! Register tape (design note §3.3): the graph lowered once to SSA ops with "fat" primitive
//! ops, linear-scan register allocation, and parameters in a separate buffer.
//!
//! Two register files: points (`[f64; 3]`, register 0 is the query point) and scalars.
//! A transform is a point op (world → local), so a shared subgraph under two placements is
//! emitted once per placement.

use std::collections::HashMap;
use std::sync::Arc;

use amg_core::{Point3, Vec3};
use amg_mesh::{BoolOp, ShellSide};
use rayon::prelude::*;

use super::prim;
use super::real::{Dual, Real, mesh_unsigned_grad};
use super::{Node, NodeId, Primitive, Scalar};
use crate::field::{FieldExpr, FieldNode, ImageField};
use crate::grid::SampledGrid;
use crate::interval::Interval;
use crate::lattice::beams::BeamIndex;
use crate::lattice::conformal::{self, ConformalMap, UvwMap};
use crate::lattice::{BeamGraph, LatticeKind, TpmsMode, strut, tpms};
use crate::sdf::MeshSdf;
use crate::{ImplicitError, ImplicitResult};

/// Tape operation codes. Operand kinds: `P` = point register, `S` = scalar register.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum OpCode {
    /// `P[dst] = M · P[a] + t`; params `m` (3 columns), `t`, then the ball radius factor
    /// (operator norm of `M`, 13 values in all).
    Xform,
    /// `S[dst] = sphere(P[a])`; params `[r]`.
    Sphere,
    /// `S[dst] = rounded_box(P[a])`; params `[hx, hy, hz, corner_r]`.
    Box,
    /// `S[dst] = cylinder(P[a])`; params `[r, half_h]`.
    Cylinder,
    /// `S[dst] = capsule(P[a])`; params `[ax, ay, az, bx, by, bz, r]`.
    Capsule,
    /// `S[dst] = cone(P[a])`; params `[r0, r1, h]`.
    Cone,
    /// `S[dst] = torus(P[a])`; params `[major, minor]`.
    Torus,
    /// `S[dst] = n·P[a] − offset`; params `[nx, ny, nz, offset]`.
    HalfSpace,
    /// `S[dst] = mesh_sdf(P[a])`; `param` indexes [`Tape::meshes`].
    MeshSdf,
    /// `S[dst] = S[a] · c`; params `[c]`.
    Scale,
    /// `S[dst] = min(S[a], S[b])`.
    Min,
    /// `S[dst] = max(S[a], S[b])`.
    Max,
    /// `S[dst] = smin(S[a], S[b], k)`; params `[k]`.
    SMin,
    /// `S[dst] = smax(S[a], S[b], k) = −smin(−a, −b, k)`; params `[k]`.
    SMax,
    /// `S[dst] = −S[a]`.
    Neg,
    /// `S[dst] = S[a] − c`; params `[c]`.
    SubC,
    /// `S[dst] = S[a] − S[b]`.
    Sub,
    /// `S[dst] = |S[a] + shift| − half`; params `[shift, half]`.
    ShellC,
    /// `S[dst] = |S[a] + c·S[b]| − S[b]/2` (`S[b]` = thickness); params `[c]`.
    Shell,
    /// `S[dst] = ramp(S[a])`; params `[i0, i1, o0, o1, curve]` (curve 0 linear, 1 smoothstep).
    Ramp,
    /// `S[dst] = tpms(P[a])` (IMP-06), the normalised TPMS value; params
    /// `[kind, kx, ky, kz, floor, clamp, lipschitz]`.
    Tpms,
    /// `S[dst] = strut_skeleton(P[a])` (IMP-06), the distance to a periodic beam skeleton;
    /// params `[ax, ay, az, n, n × (a, b − a, 1/|b − a|²)]` (mm).
    Strut,
    /// `S[dst] = beams(P[a])` (IMP-06), the distance to a beam graph; `param` indexes the
    /// tape's beam payloads.
    Beams,
    /// `S[dst] = mesh_unsigned(P[a])` (IMP-06, open faces and solid regions); `param` indexes
    /// [`Tape::meshes`].
    MeshUnsigned,
    /// `S[dst] = grid(P[a])` (IMP-12), a sampled grid; `param` indexes [`Tape::grids`].
    Grid,
    /// `S[dst] = expr(P[a])` (IMP-16), a field expression; `param` indexes
    /// [`Tape::exprs`]. CPU only.
    FieldExpr,
    /// `S[dst] = image(P[a])` (IMP-16), a projected image field; `param` indexes the image
    /// payloads. CPU only.
    Image,
    /// `S[dst] = tpms(map(P[a]))` (IMP-09), the TPMS distance estimate through a conformal
    /// map; params `[map index, kind, floor, clamp, lipschitz, near, far, margin]`. CPU only.
    MapTpms,
    /// `S[dst] = slope · excess(P[a])` (IMP-09), the empty value outside a conformal map's
    /// domain; params `[map index, slope]`. CPU only.
    MapEmpty,
}

/// One tape instruction. Unused operands are 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TapeOp {
    /// Operation.
    pub code: OpCode,
    /// Destination register.
    pub dst: u16,
    /// First operand register.
    pub a: u16,
    /// Second operand register.
    pub b: u16,
    /// Offset into [`Tape::params`] (or index into [`Tape::meshes`] for `MeshSdf`).
    pub param: u32,
}

/// A lowered graph. Immutable; evaluation needs only scratch registers.
#[derive(Clone, Debug)]
pub struct Tape {
    ops: Vec<TapeOp>,
    params: Vec<f64>,
    meshes: Vec<Arc<MeshSdf>>,
    beams: Vec<Arc<BeamIndex>>,
    grids: Vec<Arc<SampledGrid>>,
    exprs: Vec<Arc<FieldExpr>>,
    images: Vec<Arc<ImageField>>,
    maps: Vec<Arc<ConformalMap>>,
    scalar_regs: u16,
    point_regs: u16,
    out: u16,
}

impl Tape {
    /// The instructions, in evaluation order.
    pub fn ops(&self) -> &[TapeOp] {
        &self.ops
    }

    /// The parameter buffer.
    pub fn params(&self) -> &[f64] {
        &self.params
    }

    /// Mesh SDF payloads referenced by `MeshSdf` ops.
    pub fn meshes(&self) -> &[Arc<MeshSdf>] {
        &self.meshes
    }

    /// Sampled-grid payloads referenced by `Grid` ops (IMP-12).
    pub fn grids(&self) -> &[Arc<SampledGrid>] {
        &self.grids
    }

    /// Field expression payloads referenced by `FieldExpr` ops (IMP-16).
    pub fn exprs(&self) -> &[Arc<FieldExpr>] {
        &self.exprs
    }

    /// Number of scalar registers used.
    pub fn scalar_registers(&self) -> u16 {
        self.scalar_regs
    }

    /// Number of point registers used (including the input, register 0).
    pub fn point_registers(&self) -> u16 {
        self.point_regs
    }

    /// The scalar register holding the result.
    pub fn output(&self) -> u16 {
        self.out
    }

    pub(crate) fn has_mesh(&self) -> bool {
        !self.meshes.is_empty()
    }

    fn scratch<T: Real>(&self) -> (Vec<T>, Vec<[T; 3]>) {
        let z = T::c(0.0);
        (
            vec![z; self.scalar_regs as usize],
            vec![[z; 3]; self.point_regs as usize],
        )
    }

    pub(crate) fn eval(&self, p: Point3) -> f64 {
        if p.is_nan() {
            return f64::NAN;
        }
        self.with_scratch(|s, pt| self.run([p.x, p.y, p.z], s, pt))
    }

    /// Runs `f` with zeroed registers: on the stack for small tapes (no allocation per
    /// point), else on the heap.
    #[inline]
    fn with_scratch<T: Real, R>(&self, f: impl FnOnce(&mut [T], &mut [[T; 3]]) -> R) -> R {
        const S: usize = 16;
        const P: usize = 8;
        if usize::from(self.scalar_regs) <= S && usize::from(self.point_regs) <= P {
            let z = T::c(0.0);
            let (mut s, mut pt) = ([z; S], [[z; 3]; P]);
            f(&mut s, &mut pt)
        } else {
            let (mut s, mut pt) = self.scratch::<T>();
            f(&mut s, &mut pt)
        }
    }

    pub(crate) fn eval_grad(&self, p: Point3) -> (f64, Vec3) {
        if p.is_nan() {
            return (f64::NAN, Vec3::NAN);
        }
        let d = self.with_scratch(|s, pt| {
            self.run(
                [Dual::var(p.x, 0), Dual::var(p.y, 1), Dual::var(p.z, 2)],
                s,
                pt,
            )
        });
        (d.v, d.g)
    }

    pub(crate) fn eval_batch(&self, ps: &[Point3], out: &mut [f64]) {
        let n = ps.len().min(out.len());
        const CHUNK: usize = 8 * LANES;
        ps[..n]
            .par_chunks(CHUNK)
            .zip(out[..n].par_chunks_mut(CHUNK))
            .for_each_init(
                || {
                    (
                        vec![[0.0; LANES]; self.scalar_regs as usize],
                        vec![[[0.0; LANES]; 3]; self.point_regs as usize],
                    )
                },
                |(s, pt), (ps, out)| {
                    for (ps, out) in ps.chunks(LANES).zip(out.chunks_mut(LANES)) {
                        self.run_block(ps, out, s, pt);
                    }
                },
            );
    }

    /// [`run`](Self::run) for up to [`LANES`] points at once (struct of arrays). Every lane
    /// performs exactly the f64 operations of `run`, in the same order, so the values are
    /// bit-identical; only the dispatch is shared.
    fn run_block(&self, ps: &[Point3], out: &mut [f64], s: &mut [Lane], pt: &mut [[Lane; 3]]) {
        let n = ps.len().min(LANES);
        for (i, p) in ps.iter().enumerate().take(n) {
            pt[0][0][i] = p.x;
            pt[0][1][i] = p.y;
            pt[0][2][i] = p.z;
        }
        let k = &self.params[..];
        // A primitive over the lanes: `S[d][i] = f(params, P[a][i])`.
        macro_rules! prim_op {
            ($f:path, $o:expr, $a:expr, $d:expr) => {{
                let par = &k[$o..];
                let q = &pt[$a];
                let sd = &mut s[$d];
                for i in 0..n {
                    sd[i] = $f(par, &[q[0][i], q[1][i], q[2][i]]);
                }
            }};
        }
        for op in &self.ops {
            let (d, a, b) = (op.dst as usize, op.a as usize, op.b as usize);
            let o = op.param as usize;
            match op.code {
                OpCode::Xform => {
                    let q = pt[a];
                    let m = &k[o..o + 12];
                    let r = &mut pt[d];
                    for c in 0..3 {
                        let (m0, m1, m2, t) = (m[c], m[3 + c], m[6 + c], m[9 + c]);
                        for i in 0..n {
                            r[c][i] = q[0][i] * m0 + q[1][i] * m1 + q[2][i] * m2 + t;
                        }
                    }
                }
                OpCode::Sphere => prim_op!(prim::sphere, o, a, d),
                OpCode::Box => prim_op!(prim::rounded_box, o, a, d),
                OpCode::Cylinder => prim_op!(prim::cylinder, o, a, d),
                OpCode::Capsule => prim_op!(prim::capsule, o, a, d),
                OpCode::Cone => prim_op!(prim::cone, o, a, d),
                OpCode::Torus => prim_op!(prim::torus, o, a, d),
                OpCode::HalfSpace => prim_op!(prim::half_space, o, a, d),
                OpCode::MeshSdf => {
                    let m = &self.meshes[o];
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = m.signed(Point3::new(q[0][i], q[1][i], q[2][i]));
                    }
                }
                OpCode::MeshUnsigned => {
                    let m = &self.meshes[o];
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = m.unsigned(Point3::new(q[0][i], q[1][i], q[2][i]));
                    }
                }
                OpCode::Tpms => {
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = tpms::value(&k[o..], [q[0][i], q[1][i], q[2][i]]);
                    }
                }
                OpCode::MapTpms => {
                    let m = &*self.maps[map_index(k[o])];
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = conformal::tpms_value(m, &k[o..], [q[0][i], q[1][i], q[2][i]]);
                    }
                }
                OpCode::MapEmpty => {
                    let m = &*self.maps[map_index(k[o])];
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = k[o + 1] * m.excess(Point3::new(q[0][i], q[1][i], q[2][i]));
                    }
                }
                OpCode::Strut => {
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = strut::value(&k[o..], [q[0][i], q[1][i], q[2][i]]);
                    }
                }
                OpCode::Beams => {
                    let bi = &self.beams[o];
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = bi.dist(Point3::new(q[0][i], q[1][i], q[2][i]));
                    }
                }
                OpCode::Grid => {
                    let g = &self.grids[o];
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = g.value(Point3::new(q[0][i], q[1][i], q[2][i]));
                    }
                }
                OpCode::FieldExpr => {
                    let e = &self.exprs[o];
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = e.eval_arr([q[0][i], q[1][i], q[2][i]]);
                    }
                }
                OpCode::Image => {
                    let im = &self.images[o];
                    let q = &pt[a];
                    for i in 0..n {
                        s[d][i] = im.eval([q[0][i], q[1][i], q[2][i]]);
                    }
                }
                _ => {
                    let (x, y) = (s[a], s[b]);
                    let sd = &mut s[d];
                    let c = k.get(o).copied().unwrap_or(0.0);
                    match op.code {
                        OpCode::Scale => (0..n).for_each(|i| sd[i] = x[i] * c),
                        OpCode::Min => (0..n).for_each(|i| sd[i] = x[i].min(y[i])),
                        OpCode::Max => (0..n).for_each(|i| sd[i] = x[i].max(y[i])),
                        OpCode::SMin => (0..n).for_each(|i| sd[i] = prim::smin(x[i], y[i], c)),
                        OpCode::SMax => {
                            (0..n).for_each(|i| sd[i] = -prim::smin(-x[i], -y[i], c));
                        }
                        OpCode::Neg => (0..n).for_each(|i| sd[i] = -x[i]),
                        OpCode::SubC => (0..n).for_each(|i| sd[i] = x[i] - c),
                        OpCode::Sub => (0..n).for_each(|i| sd[i] = x[i] - y[i]),
                        OpCode::ShellC => {
                            let h = k[o + 1];
                            (0..n).for_each(|i| sd[i] = (x[i] + c).abs() - h);
                        }
                        OpCode::Shell => {
                            (0..n).for_each(|i| sd[i] = (x[i] + y[i] * c).abs() - y[i] * 0.5);
                        }
                        OpCode::Ramp => {
                            let r = &k[o..o + 5];
                            (0..n).for_each(|i| sd[i] = prim::ramp(r, x[i]));
                        }
                        _ => {}
                    }
                }
            }
        }
        let res = &s[self.out as usize];
        for (i, (p, v)) in ps.iter().zip(out.iter_mut()).enumerate().take(n) {
            *v = if p.is_nan() { f64::NAN } else { res[i] };
        }
    }

    #[inline]
    fn run<T: Real>(&self, p: [T; 3], s: &mut [T], pt: &mut [[T; 3]]) -> T {
        pt[0] = p;
        let k = &self.params[..];
        for op in &self.ops {
            let (d, a, b) = (op.dst as usize, op.a as usize, op.b as usize);
            let o = op.param as usize;
            match op.code {
                OpCode::Xform => {
                    let q = pt[a];
                    let m = &k[o..o + 12];
                    let mut r = [T::c(0.0); 3];
                    for (i, ri) in r.iter_mut().enumerate() {
                        *ri = q[0] * T::c(m[i])
                            + q[1] * T::c(m[3 + i])
                            + q[2] * T::c(m[6 + i])
                            + T::c(m[9 + i]);
                    }
                    pt[d] = r;
                }
                OpCode::Sphere => s[d] = prim::sphere(&k[o..], &pt[a]),
                OpCode::Box => s[d] = prim::rounded_box(&k[o..], &pt[a]),
                OpCode::Cylinder => s[d] = prim::cylinder(&k[o..], &pt[a]),
                OpCode::Capsule => s[d] = prim::capsule(&k[o..], &pt[a]),
                OpCode::Cone => s[d] = prim::cone(&k[o..], &pt[a]),
                OpCode::Torus => s[d] = prim::torus(&k[o..], &pt[a]),
                OpCode::HalfSpace => s[d] = prim::half_space(&k[o..], &pt[a]),
                OpCode::MeshSdf => s[d] = T::mesh(&self.meshes[o], &pt[a]),
                OpCode::Scale => s[d] = s[a] * T::c(k[o]),
                OpCode::Min => s[d] = s[a].min(s[b]),
                OpCode::Max => s[d] = s[a].max(s[b]),
                OpCode::SMin => s[d] = prim::smin(s[a], s[b], k[o]),
                OpCode::SMax => s[d] = -prim::smin(-s[a], -s[b], k[o]),
                OpCode::Neg => s[d] = -s[a],
                OpCode::SubC => s[d] = s[a] - T::c(k[o]),
                OpCode::Sub => s[d] = s[a] - s[b],
                OpCode::ShellC => s[d] = (s[a] + T::c(k[o])).abs() - T::c(k[o + 1]),
                OpCode::Shell => {
                    let t = s[b];
                    s[d] = (s[a] + t * T::c(k[o])).abs() - t * T::c(0.5);
                }
                OpCode::Ramp => s[d] = prim::ramp(&k[o..], s[a]),
                OpCode::Tpms => {
                    s[d] = T::ext_fn(&pt[a], |q| tpms::value(&k[o..], q), |_, _| None);
                }
                OpCode::MapTpms => {
                    let m = &*self.maps[map_index(k[o])];
                    s[d] = T::ext_fn(
                        &pt[a],
                        |q| conformal::tpms_value(m, &k[o..], q),
                        |_, _| None,
                    );
                }
                OpCode::MapEmpty => {
                    let m = &*self.maps[map_index(k[o])];
                    let slope = k[o + 1];
                    s[d] = T::ext_fn(
                        &pt[a],
                        |q| slope * m.excess(Point3::from_array(q)),
                        |_, _| None,
                    );
                }
                OpCode::Strut => {
                    s[d] = T::ext_fn(&pt[a], |q| strut::value(&k[o..], q), |_, _| None);
                }
                OpCode::Beams => {
                    let bi = &self.beams[o];
                    s[d] = T::ext_fn(&pt[a], |q| bi.dist(Point3::from_array(q)), |_, _| None);
                }
                OpCode::Grid => {
                    let g = &self.grids[o];
                    s[d] = T::ext_fn(
                        &pt[a],
                        |q| g.value(Point3::from_array(q)),
                        |q, _| Some(g.gradient(Point3::from_array(q))),
                    );
                }
                OpCode::MeshUnsigned => {
                    let m = &self.meshes[o];
                    s[d] = T::ext_fn(
                        &pt[a],
                        |q| m.unsigned(Point3::from_array(q)),
                        |q, v| Some(mesh_unsigned_grad(m, Point3::from_array(q), v)),
                    );
                }
                OpCode::FieldExpr => {
                    let e = &self.exprs[o];
                    s[d] = T::ext_fn(
                        &pt[a],
                        |q| e.eval_arr(q),
                        |q, _| Some(e.eval_grad(Point3::from_array(q)).1),
                    );
                }
                OpCode::Image => {
                    let im = &self.images[o];
                    s[d] = T::ext_fn(&pt[a], |q| im.eval(q), |_, _| None);
                }
            }
        }
        s[self.out as usize]
    }

    /// Interval evaluation over the ball `(c, r)`. Point registers hold balls (similarities
    /// map balls to balls exactly); scalar registers hold intervals.
    pub(crate) fn eval_interval(&self, c: Point3, r: f64) -> Interval {
        const S: usize = 16;
        const P: usize = 8;
        if usize::from(self.scalar_regs) <= S && usize::from(self.point_regs) <= P {
            let mut s = [Interval::EVERYTHING; S];
            let mut pt = [(Point3::ZERO, 0.0f64); P];
            self.run_interval(c, r, &mut s, &mut pt)
        } else {
            let mut s = vec![Interval::EVERYTHING; self.scalar_regs as usize];
            let mut pt = vec![(Point3::ZERO, 0.0f64); self.point_regs as usize];
            self.run_interval(c, r, &mut s, &mut pt)
        }
    }

    fn run_interval(
        &self,
        c: Point3,
        r: f64,
        s: &mut [Interval],
        pt: &mut [(Point3, f64)],
    ) -> Interval {
        pt[0] = (c, r);
        let k = &self.params[..];
        for op in &self.ops {
            let (d, a, b) = (op.dst as usize, op.a as usize, op.b as usize);
            let o = op.param as usize;
            let prim_iv = |v: f64, (c, r): (Point3, f64), scale: f64| {
                // Exact SDFs are 1-Lipschitz; the slack covers rounding of both evaluations.
                let e = 1e-13 * (1.0 + c.abs().max_element() + r + v.abs() + scale);
                Interval::new(v - r, v + r).widened(e)
            };
            let pscale = |n: usize| k[o..o + n].iter().fold(0.0f64, |a, v| a + v.abs());
            match op.code {
                OpCode::Xform => {
                    let (q, qr) = pt[a];
                    let m = &k[o..o + 13];
                    let mut nc = Point3::ZERO;
                    for i in 0..3 {
                        nc[i] = q.x * m[i] + q.y * m[3 + i] + q.z * m[6 + i] + m[9 + i];
                    }
                    let tn = Vec3::new(m[9], m[10], m[11]).abs().max_element();
                    let slack =
                        1e-13 * (nc.abs().max_element() + q.abs().max_element() * m[12] + tn);
                    pt[d] = (nc, qr * m[12] * (1.0 + 1e-12) + slack);
                }
                OpCode::Sphere => {
                    s[d] = prim_iv(prim::sphere(&k[o..], &arr(pt[a].0)), pt[a], pscale(1))
                }
                OpCode::Box => {
                    s[d] = prim_iv(prim::rounded_box(&k[o..], &arr(pt[a].0)), pt[a], pscale(4))
                }
                OpCode::Cylinder => {
                    s[d] = prim_iv(prim::cylinder(&k[o..], &arr(pt[a].0)), pt[a], pscale(2))
                }
                OpCode::Capsule => {
                    s[d] = prim_iv(prim::capsule(&k[o..], &arr(pt[a].0)), pt[a], pscale(7))
                }
                OpCode::Cone => {
                    s[d] = prim_iv(prim::cone(&k[o..], &arr(pt[a].0)), pt[a], pscale(3))
                }
                OpCode::Torus => {
                    s[d] = prim_iv(prim::torus(&k[o..], &arr(pt[a].0)), pt[a], pscale(2))
                }
                OpCode::HalfSpace => {
                    s[d] = prim_iv(prim::half_space(&k[o..], &arr(pt[a].0)), pt[a], pscale(4));
                }
                OpCode::MeshSdf => s[d] = mesh_interval(&self.meshes[o], pt[a]),
                OpCode::MeshUnsigned => {
                    let (c, r) = pt[a];
                    let m = &self.meshes[o];
                    let e = 1e-9 * (1.0 + c.abs().max_element() + r);
                    let v = m.unsigned(c);
                    s[d] = Interval::new((v - r).max(0.0), (v + r).min(m.band())).widened(e);
                }
                OpCode::MapTpms => {
                    let (c, r) = pt[a];
                    let kk = &k[o..o + conformal::TPMS_PARAMS];
                    let (lo, hi) =
                        conformal::tpms_interval(&*self.maps[map_index(kk[0])], kk, c, r);
                    let e = 1e-11 * (1.0 + c.abs().max_element() + r + lo.abs().max(hi.abs()));
                    s[d] = Interval::new(lo, hi).widened(e);
                }
                OpCode::MapEmpty => {
                    let (c, r) = pt[a];
                    let m = &*self.maps[map_index(k[o])];
                    let slope = k[o + 1];
                    let v = m.excess(c);
                    let lr = m.excess_lipschitz() * r;
                    let sat = 2.0 * m.margin();
                    let e = 1e-11 * (1.0 + c.abs().max_element() + r + v.abs()) * slope.max(1.0);
                    s[d] = Interval::new(slope * (v - lr), slope * (v + lr).min(sat)).widened(e);
                }
                OpCode::Tpms => {
                    let (c, r) = pt[a];
                    let kk = &k[o..o + tpms::PARAMS];
                    let v = tpms::value(kk, arr(c));
                    let e = 1e-11 * (1.0 + c.abs().max_element() + r + v.abs());
                    let lr = kk[6] * r;
                    s[d] = Interval::new((v - lr).max(-kk[5]), (v + lr).min(kk[5])).widened(e);
                }
                OpCode::Strut => {
                    let (c, r) = pt[a];
                    let v = strut::value(&k[o..], arr(c));
                    let e = 1e-12 * (1.0 + c.abs().max_element() + r + v.abs() + pscale(3));
                    s[d] = Interval::new((v - r).max(0.0), v + r).widened(e);
                }
                OpCode::Beams => {
                    let (c, r) = pt[a];
                    let v = self.beams[o].dist(c);
                    let e = 1e-12 * (1.0 + c.abs().max_element() + r + v.abs());
                    s[d] = Interval::new(v - r, v + r).widened(e);
                }
                OpCode::Grid => {
                    let (c, r) = pt[a];
                    s[d] = self.grids[o].interval_ball(c, r);
                }
                OpCode::FieldExpr => {
                    let (c, r) = pt[a];
                    s[d] = self.exprs[o].interval_ball(c, r);
                }
                OpCode::Image => {
                    let (c, r) = pt[a];
                    s[d] = self.images[o].interval_ball(c, r);
                }
                OpCode::Scale => s[d] = s[a].scale(k[o]),
                OpCode::Min => s[d] = s[a].min(s[b]),
                OpCode::Max => s[d] = s[a].max(s[b]),
                OpCode::SMin => s[d] = smin_interval(s[a], s[b], k[o]),
                OpCode::SMax => s[d] = -smin_interval(-s[a], -s[b], k[o]),
                OpCode::Neg => s[d] = -s[a],
                OpCode::SubC => s[d] = s[a] - Interval::point(k[o]),
                OpCode::Sub => s[d] = s[a] - s[b],
                OpCode::ShellC => {
                    s[d] = (s[a] + Interval::point(k[o])).abs() - Interval::point(k[o + 1]);
                }
                OpCode::Shell => {
                    let t = s[b];
                    s[d] = (s[a] + t.scale(k[o])).abs() - t.scale(0.5);
                }
                OpCode::Ramp => {
                    let kk = &k[o..o + 5];
                    let (y0, y1) = (prim::ramp(kk, s[a].lo), prim::ramp(kk, s[a].hi));
                    let e = 1e-14 * (kk[2].abs() + kk[3].abs());
                    s[d] = Interval::new(y0.min(y1), y0.max(y1)).widened(e);
                }
            }
            if op.code != OpCode::Xform && (s[d].lo.is_nan() || s[d].hi.is_nan()) {
                s[d] = Interval::EVERYTHING;
            }
        }
        s[self.out as usize]
    }
}

fn arr(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// smin is non-decreasing in both arguments, so the interval is spanned by the corners.
fn smin_interval(a: Interval, b: Interval, k: f64) -> Interval {
    let lo = prim::smin(a.lo, b.lo, k);
    let hi = prim::smin(a.hi, b.hi, k);
    let e = 1e-14 * (k + lo.abs().max(hi.abs()));
    Interval::new(lo, hi).widened(e)
}

fn mesh_interval(m: &MeshSdf, (c, r): (Point3, f64)) -> Interval {
    let band = m.band();
    let e = 1e-9 * (1.0 + c.abs().max_element() + r);
    if m.is_closed() {
        let v = m.signed(c);
        Interval::new((v - r).max(-band), (v + r).min(band)).widened(e)
    } else {
        // |d| is 1-Lipschitz, the sign is not.
        let hi = (m.unsigned(c) + r).min(band);
        Interval::new(-hi, hi).widened(e)
    }
}

/// Points per block of [`Tape::run_block`].
const LANES: usize = 64;
type Lane = [f64; LANES];

/// The map payload index stored in a params slot.
#[inline]
#[allow(
    clippy::cast_possible_truncation,
    clippy::cast_sign_loss,
    reason = "an index written by the lowering as an exact f64"
)]
fn map_index(v: f64) -> usize {
    v as usize
}

// ── lowering ────────────────────────────────────────────────────────────────────────────

#[derive(Clone, Copy)]
struct VInst {
    code: OpCode,
    dst: u32,
    a: u32,
    b: u32,
    param: u32,
}

impl OpCode {
    /// (dst is a point, a is a point, uses b).
    pub(crate) fn kinds(self) -> (bool, bool, bool) {
        use OpCode::*;
        match self {
            Xform => (true, true, false),
            Sphere | Box | Cylinder | Capsule | Cone | Torus | HalfSpace | MeshSdf | Tpms
            | Strut | Beams | MeshUnsigned | Grid | FieldExpr | Image | MapTpms | MapEmpty => {
                (false, true, false)
            }
            Scale | Neg | SubC | ShellC | Ramp => (false, false, false),
            Min | Max | SMin | SMax | Sub | Shell => (false, false, true),
        }
    }
}

struct Lower {
    insts: Vec<VInst>,
    params: Vec<f64>,
    meshes: Vec<Arc<MeshSdf>>,
    mesh_index: HashMap<*const MeshSdf, u32>,
    beams: Vec<Arc<BeamIndex>>,
    beam_index: HashMap<*const BeamGraph, u32>,
    grids: Vec<Arc<SampledGrid>>,
    grid_index: HashMap<*const SampledGrid, u32>,
    exprs: Vec<Arc<FieldExpr>>,
    expr_index: HashMap<*const FieldExpr, u32>,
    images: Vec<Arc<ImageField>>,
    maps: Vec<Arc<ConformalMap>>,
    map_index: HashMap<*const ConformalMap, u32>,
    n_scalar: u32,
    n_point: u32,
}

impl Lower {
    fn emit(&mut self, code: OpCode, a: u32, b: u32, params: &[f64]) -> u32 {
        let param = self.params.len() as u32;
        self.params.extend_from_slice(params);
        let dst = if code.kinds().0 {
            self.n_point += 1;
            self.n_point - 1
        } else {
            self.n_scalar += 1;
            self.n_scalar - 1
        };
        self.insts.push(VInst {
            code,
            dst,
            a,
            b,
            param,
        });
        dst
    }

    /// Emits an op whose `param` is a payload index rather than a params offset.
    fn emit_payload(&mut self, code: OpCode, a: u32, index: u32) -> u32 {
        let dst = self.emit(code, a, 0, &[]);
        if let Some(last) = self.insts.last_mut() {
            last.param = index;
        }
        dst
    }

    /// An unsigned-distance op on a new mesh payload.
    fn emit_unsigned(&mut self, m: Arc<MeshSdf>, a: u32) -> u32 {
        self.meshes.push(m);
        let idx = self.meshes.len() as u32 - 1;
        self.emit_payload(OpCode::MeshUnsigned, a, idx)
    }
}

/// The faces of `m` whose group satisfies `keep`, as an (open) mesh SDF with band `band`;
/// `None` when no face is kept.
fn sub_mesh(
    m: &MeshSdf,
    keep: impl Fn(amg_mesh::FaceGroupId) -> bool,
    band: f64,
) -> ImplicitResult<Option<Arc<MeshSdf>>> {
    let mesh = m.spatial().mesh();
    let tris: Vec<[u32; 3]> = mesh
        .tris
        .iter()
        .zip(mesh.groups.per_face())
        .filter(|(_, g)| keep(**g))
        .map(|(t, _)| *t)
        .collect();
    if tris.is_empty() {
        return Ok(None);
    }
    let mut sub = amg_mesh::IndexedMesh::new(mesh.positions.clone(), tris)?;
    sub.compact();
    let spatial = amg_mesh::MeshSpatial::build(
        Arc::new(sub),
        &amg_mesh::BvhOpts::default(),
        &amg_jobs::JobCtx::detached(),
    )?;
    Ok(Some(Arc::new(MeshSdf::new(Arc::new(spatial), band))))
}

/// Lowers the graph at `root` to a tape.
pub(crate) fn lower(nodes: &[Node], root: NodeId) -> ImplicitResult<Tape> {
    // Subtree sizes (DAG sharing over-counted): evaluate the bigger operand first, which
    // keeps fewer registers live (Sethi–Ullman heuristic).
    let mut size = vec![0u64; nodes.len()];
    for (i, n) in nodes.iter().enumerate() {
        size[i] = 1 + n
            .children()
            .iter()
            .map(|c| size[c.0 as usize])
            .fold(0u64, u64::saturating_add);
    }
    let mut lw = Lower {
        insts: Vec::new(),
        params: Vec::new(),
        meshes: Vec::new(),
        mesh_index: HashMap::new(),
        beams: Vec::new(),
        beam_index: HashMap::new(),
        grids: Vec::new(),
        grid_index: HashMap::new(),
        exprs: Vec::new(),
        expr_index: HashMap::new(),
        images: Vec::new(),
        maps: Vec::new(),
        map_index: HashMap::new(),
        n_scalar: 0,
        n_point: 1, // point vreg 0 = the query point
    };
    // memo: (node, point vreg) → scalar vreg; xctx: (xform node, point vreg) → child point vreg.
    let mut memo: HashMap<(u32, u32), u32> = HashMap::new();
    let mut xctx: HashMap<(u32, u32), u32> = HashMap::new();
    let mut stack: Vec<(NodeId, u32, bool)> = vec![(root, 0, false)];
    while let Some((id, ctx, expanded)) = stack.pop() {
        if memo.contains_key(&(id.0, ctx)) {
            continue;
        }
        let node = &nodes[id.0 as usize];
        if !expanded {
            stack.push((id, ctx, true));
            let mut req: Vec<(NodeId, u32)> = match node {
                Node::Xform { child, xf } => {
                    let inv = xf.rigid.inverse();
                    let s = 1.0 / xf.scale;
                    let m = inv.matrix3 * s;
                    let t = inv.translation * s;
                    let mut p = Vec::with_capacity(13);
                    p.extend_from_slice(&m.to_cols_array());
                    p.extend_from_slice(&t.to_array());
                    p.push(s);
                    let pc = lw.emit(OpCode::Xform, ctx, 0, &p);
                    xctx.insert((id.0, ctx), pc);
                    vec![(*child, pc)]
                }
                _ => node.children().into_iter().map(|c| (c, ctx)).collect(),
            };
            // The stack is LIFO: push the smaller operand first so the bigger one runs first.
            let b_first =
                matches!(node, Node::Bool { a, b, .. } if size[a.0 as usize] < size[b.0 as usize]);
            if !b_first {
                req.reverse();
            }
            for (c, cc) in req {
                if !memo.contains_key(&(c.0, cc)) {
                    stack.push((c, cc, false));
                }
            }
            continue;
        }
        let val = |memo: &HashMap<(u32, u32), u32>, c: NodeId, cc: u32| memo[&(c.0, cc)];
        // A `Scalar` operand: (register of a field-driven value, or the constant).
        let scalar = |memo: &HashMap<(u32, u32), u32>, lw: &mut Lower, s: &Scalar| match s {
            Scalar::Const(c) => (None, *c),
            Scalar::Field { field, ramp } => {
                let f = val(memo, *field, ctx);
                (Some(lw.emit(OpCode::Ramp, f, 0, &ramp.params())), 0.0)
            }
        };
        let out = match node {
            Node::Prim(p) => {
                let (code, k): (OpCode, Vec<f64>) = match p {
                    Primitive::Sphere { r } => (OpCode::Sphere, vec![*r]),
                    Primitive::Box { half, corner_r } => {
                        (OpCode::Box, vec![half.x, half.y, half.z, *corner_r])
                    }
                    Primitive::Cylinder { r, half_h } => (OpCode::Cylinder, vec![*r, *half_h]),
                    Primitive::Capsule { a, b, r } => {
                        (OpCode::Capsule, vec![a.x, a.y, a.z, b.x, b.y, b.z, *r])
                    }
                    Primitive::Cone { r0, r1, h } => (OpCode::Cone, vec![*r0, *r1, *h]),
                    Primitive::Torus { major, minor } => (OpCode::Torus, vec![*major, *minor]),
                    Primitive::HalfSpace { normal, offset } => (
                        OpCode::HalfSpace,
                        vec![normal.x, normal.y, normal.z, *offset],
                    ),
                };
                lw.emit(code, ctx, 0, &k)
            }
            Node::MeshSdf(m) => {
                let next = lw.meshes.len() as u32;
                let idx = *lw.mesh_index.entry(Arc::as_ptr(m)).or_insert(next);
                if idx == next {
                    lw.meshes.push(m.clone());
                }
                // MeshSdf's `param` is the payload index, not a params offset.
                lw.emit_payload(OpCode::MeshSdf, ctx, idx)
            }
            Node::Grid(g) | Node::Field(FieldNode::Grid(g)) => {
                let next = lw.grids.len() as u32;
                let idx = *lw.grid_index.entry(Arc::as_ptr(g)).or_insert(next);
                if idx == next {
                    lw.grids.push(g.clone());
                }
                lw.emit_payload(OpCode::Grid, ctx, idx)
            }
            // |d| = |d + 0| - 0 (runs on the GPU).
            Node::Field(FieldNode::Distance { sdf }) => {
                let v = val(&memo, *sdf, ctx);
                lw.emit(OpCode::ShellC, v, 0, &[0.0, 0.0])
            }
            Node::Field(FieldNode::Expr(e)) => {
                let next = lw.exprs.len() as u32;
                let idx = *lw.expr_index.entry(Arc::as_ptr(e)).or_insert(next);
                if idx == next {
                    lw.exprs.push(e.clone());
                }
                lw.emit_payload(OpCode::FieldExpr, ctx, idx)
            }
            Node::Field(FieldNode::Image {
                image,
                plane_to_world,
                size,
            }) => {
                lw.images.push(Arc::new(ImageField::new(
                    image.clone(),
                    plane_to_world,
                    *size,
                )));
                let idx = lw.images.len() as u32 - 1;
                lw.emit_payload(OpCode::Image, ctx, idx)
            }
            Node::Lattice(lat) => {
                let pc = if lat.frame == amg_core::Transform::IDENTITY {
                    ctx
                } else {
                    let inv = lat.frame.inverse();
                    let mut p = Vec::with_capacity(13);
                    p.extend_from_slice(&inv.matrix3.to_cols_array());
                    p.extend_from_slice(&inv.translation.to_array());
                    p.push(1.0);
                    lw.emit(OpCode::Xform, ctx, 0, &p)
                };
                let cell = lat.cell.to_array();
                match &lat.kind {
                    LatticeKind::Tpms { kind, mode } => {
                        let map = lat.map.as_ref().map(|m| {
                            let next = lw.maps.len() as u32;
                            let idx = *lw.map_index.entry(Arc::as_ptr(m)).or_insert(next);
                            if idx == next {
                                lw.maps.push(m.clone());
                            }
                            (idx, &**m)
                        });
                        let v = match map {
                            None => lw.emit(OpCode::Tpms, pc, 0, &tpms::params(*kind, cell)),
                            Some((idx, m)) => lw.emit(
                                OpCode::MapTpms,
                                pc,
                                0,
                                &conformal::tpms_params(idx, *kind, m),
                            ),
                        };
                        let v = if *mode == TpmsMode::NetworkInverse {
                            lw.emit(OpCode::Neg, v, 0, &[])
                        } else {
                            v
                        };
                        let v = match (mode, scalar(&memo, &mut lw, &lat.thickness)) {
                            (TpmsMode::Sheet, (None, t)) => {
                                lw.emit(OpCode::ShellC, v, 0, &[0.0, 0.5 * t])
                            }
                            (TpmsMode::Sheet, (Some(t), _)) => lw.emit(OpCode::Shell, v, t, &[0.0]),
                            (_, (None, c)) => lw.emit(OpCode::SubC, v, 0, &[c]),
                            (_, (Some(c), _)) => lw.emit(OpCode::Sub, v, c, &[]),
                        };
                        match map {
                            None => v,
                            Some((idx, m)) => {
                                let slope = conformal::empty_slope(
                                    m,
                                    super::scalar_abs_max(&lat.thickness),
                                );
                                let e = lw.emit(OpCode::MapEmpty, pc, 0, &[f64::from(idx), slope]);
                                lw.emit(OpCode::Max, v, e, &[])
                            }
                        }
                    }
                    LatticeKind::Strut(u) => {
                        let v = lw.emit(OpCode::Strut, pc, 0, &strut::params(u, cell));
                        match scalar(&memo, &mut lw, &lat.thickness) {
                            (None, t) => lw.emit(OpCode::SubC, v, 0, &[0.5 * t]),
                            (Some(t), _) => {
                                let r = lw.emit(OpCode::Scale, t, 0, &[0.5]);
                                lw.emit(OpCode::Sub, v, r, &[])
                            }
                        }
                    }
                    LatticeKind::Beams(g) => {
                        let next = lw.beams.len() as u32;
                        let idx = *lw.beam_index.entry(Arc::as_ptr(g)).or_insert(next);
                        if idx == next {
                            lw.beams.push(Arc::new(BeamIndex::new(g)));
                        }
                        lw.emit_payload(OpCode::Beams, pc, idx)
                    }
                }
            }
            Node::InBody {
                lattice,
                body,
                skin,
                solid_regions,
            } => {
                let s = val(&memo, *body, ctx);
                let l = val(&memo, *lattice, ctx);
                let mut res = lw.emit(OpCode::Max, l, s, &[]);
                let body_mesh = match &nodes[body.0 as usize] {
                    Node::MeshSdf(m) => Some(m.clone()),
                    _ => None,
                };
                let reach = skin
                    .as_ref()
                    .map_or(0.0, |sk| super::scalar_range(&sk.thickness).hi)
                    .max(solid_regions.iter().fold(0.0, |a, r| a.max(r.distance)));
                let band = 2.0 * reach + 1.0;
                if let Some(sk) = skin {
                    let wall = match scalar(&memo, &mut lw, &sk.thickness) {
                        (None, t) => lw.emit(OpCode::ShellC, s, 0, &[0.5 * t, 0.5 * t]),
                        (Some(t), _) => lw.emit(OpCode::Shell, s, t, &[0.5]),
                    };
                    let wall = match (&body_mesh, sk.open_groups.is_empty()) {
                        (Some(m), false) => {
                            let open = |g| sk.open_groups.binary_search(&g).is_ok();
                            match (sub_mesh(m, open, band)?, sub_mesh(m, |g| !open(g), band)?) {
                                // Every face is open: no skin.
                                (_, None) => None,
                                (None, Some(_)) => Some(wall),
                                (Some(om), Some(cm)) => {
                                    let d_o = lw.emit_unsigned(om, ctx);
                                    let d_c = lw.emit_unsigned(cm, ctx);
                                    let diff = lw.emit(OpCode::Sub, d_c, d_o, &[]);
                                    Some(lw.emit(OpCode::Max, wall, diff, &[]))
                                }
                            }
                        }
                        _ => Some(wall),
                    };
                    if let Some(w) = wall {
                        res = lw.emit(OpCode::Min, res, w, &[]);
                    }
                }
                for r in solid_regions {
                    let Some(m) = &body_mesh else { continue };
                    let Some(sm) = sub_mesh(m, |g| r.groups.binary_search(&g).is_ok(), band)?
                    else {
                        continue;
                    };
                    let dg = lw.emit_unsigned(sm, ctx);
                    let x = lw.emit(OpCode::SubC, dg, 0, &[r.distance]);
                    let y = lw.emit(OpCode::Max, x, s, &[]);
                    res = lw.emit(OpCode::Min, res, y, &[]);
                }
                res
            }
            Node::Xform { child, xf } => {
                let pc = xctx[&(id.0, ctx)];
                let v = val(&memo, *child, pc);
                if xf.scale.to_bits() == 1.0f64.to_bits() {
                    v
                } else {
                    lw.emit(OpCode::Scale, v, 0, &[xf.scale])
                }
            }
            Node::Bool { op, a, b, blend } => {
                let (va, vb) = (val(&memo, *a, ctx), val(&memo, *b, ctx));
                let smooth = *blend > 0.0;
                match op {
                    BoolOp::Union if smooth => lw.emit(OpCode::SMin, va, vb, &[*blend]),
                    BoolOp::Union => lw.emit(OpCode::Min, va, vb, &[]),
                    BoolOp::Intersection if smooth => lw.emit(OpCode::SMax, va, vb, &[*blend]),
                    BoolOp::Intersection => lw.emit(OpCode::Max, va, vb, &[]),
                    BoolOp::Difference => {
                        let nb = lw.emit(OpCode::Neg, vb, 0, &[]);
                        if smooth {
                            lw.emit(OpCode::SMax, va, nb, &[*blend])
                        } else {
                            lw.emit(OpCode::Max, va, nb, &[])
                        }
                    }
                }
            }
            Node::Offset { child, distance } => {
                let v = val(&memo, *child, ctx);
                match scalar(&memo, &mut lw, distance) {
                    (None, c) => lw.emit(OpCode::SubC, v, 0, &[c]),
                    (Some(r), _) => lw.emit(OpCode::Sub, v, r, &[]),
                }
            }
            Node::Shell {
                child,
                thickness,
                side,
            } => {
                let v = val(&memo, *child, ctx);
                let c = match side {
                    ShellSide::Inside => 0.5,
                    ShellSide::Outside => -0.5,
                    ShellSide::Both => 0.0,
                };
                match scalar(&memo, &mut lw, thickness) {
                    (None, t) => lw.emit(OpCode::ShellC, v, 0, &[c * t, 0.5 * t]),
                    (Some(t), _) => lw.emit(OpCode::Shell, v, t, &[c]),
                }
            }
        };
        memo.insert((id.0, ctx), out);
    }
    let out = memo[&(root.0, 0)];
    allocate(lw, out)
}

/// Linear-scan register allocation over the SSA instruction list.
fn allocate(lw: Lower, out: u32) -> ImplicitResult<Tape> {
    let n = lw.insts.len();
    const LIVE_OUT: usize = usize::MAX;
    let mut last_s = vec![0usize; lw.n_scalar as usize];
    let mut last_p = vec![0usize; lw.n_point as usize];
    for (i, ins) in lw.insts.iter().enumerate() {
        let (_, a_pt, uses_b) = ins.code.kinds();
        if a_pt {
            last_p[ins.a as usize] = i;
        } else {
            last_s[ins.a as usize] = i;
        }
        if uses_b {
            last_s[ins.b as usize] = i;
        }
    }
    last_s[out as usize] = LIVE_OUT;

    let mut phys_s = vec![u32::MAX; lw.n_scalar as usize];
    let mut phys_p = vec![u32::MAX; lw.n_point as usize];
    phys_p[0] = 0;
    let (mut free_s, mut free_p): (Vec<u32>, Vec<u32>) = (Vec::new(), Vec::new());
    let (mut used_s, mut used_p) = (0u32, 1u32);
    let take = |free: &mut Vec<u32>, used: &mut u32| -> u32 {
        // Lowest free register first (deterministic, compact).
        if let Some((i, _)) = free.iter().enumerate().min_by_key(|(_, r)| **r) {
            free.swap_remove(i)
        } else {
            *used += 1;
            *used - 1
        }
    };
    let mut ops = Vec::with_capacity(n);
    for (i, ins) in lw.insts.iter().enumerate() {
        let (dst_pt, a_pt, uses_b) = ins.code.kinds();
        let a = if a_pt {
            phys_p[ins.a as usize]
        } else {
            phys_s[ins.a as usize]
        };
        let b = if uses_b { phys_s[ins.b as usize] } else { 0 };
        // Free operands that die here (the interpreter reads operands before writing dst).
        if a_pt {
            if last_p[ins.a as usize] == i {
                free_p.push(a);
            }
        } else if last_s[ins.a as usize] == i {
            free_s.push(a);
        }
        if uses_b && last_s[ins.b as usize] == i && !(!a_pt && ins.a == ins.b) {
            free_s.push(b);
        }
        let dst = if dst_pt {
            let r = take(&mut free_p, &mut used_p);
            phys_p[ins.dst as usize] = r;
            r
        } else {
            let r = take(&mut free_s, &mut used_s);
            phys_s[ins.dst as usize] = r;
            r
        };
        let lim = u32::from(u16::MAX);
        if used_s > lim || used_p > lim {
            return Err(ImplicitError::TapeTooLarge(lim));
        }
        ops.push(TapeOp {
            code: ins.code,
            dst: dst as u16,
            a: a as u16,
            b: b as u16,
            param: ins.param,
        });
    }
    Ok(Tape {
        ops,
        params: lw.params,
        meshes: lw.meshes,
        beams: lw.beams,
        grids: lw.grids,
        exprs: lw.exprs,
        images: lw.images,
        maps: lw.maps,
        scalar_regs: used_s.max(1) as u16,
        point_regs: used_p as u16,
        out: phys_s[out as usize] as u16,
    })
}
