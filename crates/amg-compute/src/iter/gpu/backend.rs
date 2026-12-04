//! The wgpu `VectorBackend` of the PCG loop, one instantiation per precision.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicU8, Ordering};
use std::time::Duration;

use amg_jobs::JobCtx;
use amg_jobs::gpu::{GpuError, wgpu};

use super::super::PcgOpts;
use super::super::backend::{Coef, PcgState, Status, Step, V, VectorBackend, slot};
use super::{GpuOperator, GpuPreconditioner, bind, uniform, wgsl};
use crate::gpu::{ComputeCtx, GpuVec, Kernel};
use crate::precision::{GpuReal, Precision};
use crate::prim::Primitives;
use crate::{ComputeError, ComputeResult};

/// Workgroups of the first dot pass at most; each covers a contiguous chunk.
pub(super) const MAX_DOT_GROUPS: u64 = 1024;
/// Elements per workgroup of the first dot pass below which fewer groups are used.
pub(super) const DOT_TILE: u64 = 2048;
/// Longest single wait for a state request: bounds how late a cancel is noticed.
const WAIT_SLICE: Duration = Duration::from_millis(5);

const PENDING: u8 = 0;
const MAPPED: u8 = 1;
const FAILED: u8 = 2;

/// An in-flight read of the scalar state and the status words.
pub(crate) struct Pending {
    staging: wgpu::Buffer,
    submission: Option<wgpu::SubmissionIndex>,
    flag: Arc<AtomicU8>,
}

#[derive(Clone, PartialEq, Eq, Hash)]
enum Key {
    Sub(V, V, V),
    Axpy(Coef, V, V),
    Xpby(V, Coef, V),
    Dots(Vec<(V, V)>),
    Final(Step, usize),
}

struct Kernels {
    sub: Kernel,
    axpy: Kernel,
    xpby: Kernel,
    /// Index `pairs − 1`.
    partials: [Kernel; 3],
    fin: [Kernel; 3],
}

pub(crate) struct GpuBackend<'a, R: GpuReal> {
    cx: &'a mut ComputeCtx,
    a: &'a dyn GpuOperator<R>,
    m: &'a dyn GpuPreconditioner<R>,
    x: &'a GpuVec<R>,
    b: &'a GpuVec<R>,
    /// `R, Z, P, Q`.
    work: [GpuVec<R>; 4],
    scal: GpuVec<R>,
    stat: GpuVec<u32>,
    hist: GpuVec<R>,
    part: GpuVec<R>,
    k: Kernels,
    n: u64,
    groups: u32,
    chunk: u32,
    uniforms: HashMap<[u32; 4], wgpu::Buffer>,
    binds: HashMap<Key, wgpu::BindGroup>,
}

fn prim_kernel<R: GpuReal>(
    prim: &Primitives,
    cx: &ComputeCtx,
    name: &str,
    src: impl FnOnce() -> String,
) -> ComputeResult<Kernel> {
    let key = format!(
        "iter_{name}_{}",
        if R::PRECISION == Precision::F64 {
            "f64"
        } else {
            "f32"
        }
    );
    prim.kernel(cx.gpu(), &key, R::PRECISION, src)
}

impl<'a, R: GpuReal> GpuBackend<'a, R> {
    pub(crate) fn new(
        cx: &'a mut ComputeCtx,
        prim: &Primitives,
        a: &'a dyn GpuOperator<R>,
        m: &'a dyn GpuPreconditioner<R>,
        b: &'a GpuVec<R>,
        x: &'a GpuVec<R>,
        opts: &PcgOpts,
    ) -> ComputeResult<Self> {
        let n = a.dim();
        if n > u64::from(u32::MAX) {
            return Err(ComputeError::Shape(format!(
                "pcg_gpu: {n} rows exceed the u32 indices of the kernels"
            )));
        }
        let k = Kernels {
            sub: prim_kernel::<R>(prim, cx, "sub", || wgsl::SUB.to_owned())?,
            axpy: prim_kernel::<R>(prim, cx, "axpy", || wgsl::AXPY.to_owned())?,
            xpby: prim_kernel::<R>(prim, cx, "xpby", || wgsl::XPBY.to_owned())?,
            partials: [
                prim_kernel::<R>(prim, cx, "dot_partials1", || wgsl::dot_partials(1))?,
                prim_kernel::<R>(prim, cx, "dot_partials2", || wgsl::dot_partials(2))?,
                prim_kernel::<R>(prim, cx, "dot_partials3", || wgsl::dot_partials(3))?,
            ],
            fin: [
                prim_kernel::<R>(prim, cx, "dot_final1", || wgsl::dot_final(1))?,
                prim_kernel::<R>(prim, cx, "dot_final2", || wgsl::dot_final(2))?,
                prim_kernel::<R>(prim, cx, "dot_final3", || wgsl::dot_final(3))?,
            ],
        };
        let gpu = cx.gpu_arc();
        let groups = n.div_ceil(DOT_TILE).clamp(1, MAX_DOT_GROUPS);
        let chunk = n.div_ceil(groups).next_multiple_of(256);
        let zeroed = |label: &str, len: u64| GpuVec::<R>::zeroed(&gpu, label, len);
        let work = [
            zeroed("pcg r", n)?,
            zeroed("pcg z", n)?,
            zeroed("pcg p", n)?,
            zeroed("pcg q", n)?,
        ];
        let mut scal0 = [R::from_f64(0.0); slot::COUNT];
        scal0[slot::TOL2] = R::from_f64(opts.rel_tol * opts.rel_tol);
        let scal = zeroed("pcg scalars", slot::COUNT as u64)?;
        scal.write(&gpu, 0, &scal0);
        let stat = GpuVec::<u32>::zeroed(&gpu, "pcg status", 4)?;
        let hist = zeroed("pcg history", u64::from(opts.max_iter) + 1)?;
        let part = zeroed("pcg dot partials", 3 * groups)?;
        Ok(GpuBackend {
            cx,
            a,
            m,
            x,
            b,
            work,
            scal,
            stat,
            hist,
            part,
            k,
            n,
            groups: groups as u32,
            chunk: chunk as u32,
            uniforms: HashMap::new(),
            binds: HashMap::new(),
        })
    }

    fn vec(&self, v: V) -> &GpuVec<R> {
        match v {
            V::X => self.x,
            V::B => self.b,
            V::R => &self.work[0],
            V::Z => &self.work[1],
            V::P => &self.work[2],
            V::Q => &self.work[3],
        }
    }

    fn uniform(&mut self, words: [u32; 4]) -> wgpu::Buffer {
        let gpu = self.cx.gpu_arc();
        self.uniforms
            .entry(words)
            .or_insert_with(|| uniform(&gpu, "pcg params", words))
            .clone()
    }

    /// The bind group of `key`, made on first use with `params` and `res`.
    fn group(
        &mut self,
        key: Key,
        kernel: &Kernel,
        params: [u32; 4],
        res: &[V],
        tail: &[&wgpu::Buffer],
    ) -> wgpu::BindGroup {
        if let Some(g) = self.binds.get(&key) {
            return g.clone();
        }
        let u = self.uniform(params);
        let mut entries: Vec<wgpu::BindingResource<'_>> =
            res.iter().map(|&v| self.vec(v).binding()).collect();
        entries.extend(tail.iter().map(|b| b.as_entire_binding()));
        let g = bind(self.cx.gpu(), kernel, &u, &entries);
        self.binds.insert(key, g.clone());
        g
    }

    fn coef_words(c: Coef) -> (u32, u32) {
        match c {
            Coef::Alpha => (slot::ALPHA as u32, 0),
            Coef::NegAlpha => (slot::ALPHA as u32, 1),
            Coef::Beta => (slot::BETA as u32, 0),
        }
    }

    fn launch(&mut self, kernel: &Kernel, g: &wgpu::BindGroup) {
        self.cx.dispatch_1d(kernel, &[g], self.n);
    }
}

impl<R: GpuReal> VectorBackend for GpuBackend<'_, R> {
    type Pending = Pending;
    const LAG: usize = 1;
    const CHECK_EACH: bool = false;

    fn apply_op(&mut self, x: V, y: V) -> ComputeResult<()> {
        let (a, cx) = (self.a, &mut *self.cx);
        let (xv, yv) = match (x, y) {
            (V::X, V::Q) => (self.x, &self.work[3]),
            (V::P, V::Q) => (&self.work[2], &self.work[3]),
            _ => unreachable!("PCG applies A to x or p only"),
        };
        a.apply(cx, xv, yv)
    }

    fn apply_precond(&mut self, r: V, z: V) -> ComputeResult<()> {
        debug_assert!(r == V::R && z == V::Z);
        self.m.apply(self.cx, &self.work[0], &self.work[1])
    }

    fn copy(&mut self, src: V, dst: V) -> ComputeResult<()> {
        let (s, d) = (src as usize - 2, dst as usize - 2);
        self.cx.copy(&self.work[s], &self.work[d]);
        Ok(())
    }

    fn sub(&mut self, a: V, b: V, out: V) -> ComputeResult<()> {
        let k = self.k.sub.clone();
        let g = self.group(
            Key::Sub(a, b, out),
            &k,
            [self.n as u32, 0, 0, 0],
            &[a, b, out],
            &[],
        );
        self.launch(&k, &g);
        Ok(())
    }

    fn axpy(&mut self, c: Coef, x: V, y: V) -> ComputeResult<()> {
        let k = self.k.axpy.clone();
        let (idx, neg) = Self::coef_words(c);
        let scal = self.scal.buffer().clone();
        // Bindings: x, scal, y.
        let g = if let Some(g) = self.binds.get(&Key::Axpy(c, x, y)) {
            g.clone()
        } else {
            let u = self.uniform([self.n as u32, idx, neg, 0]);
            let g = bind(
                self.cx.gpu(),
                &k,
                &u,
                &[
                    self.vec(x).binding(),
                    scal.as_entire_binding(),
                    self.vec(y).binding(),
                ],
            );
            self.binds.insert(Key::Axpy(c, x, y), g.clone());
            g
        };
        self.launch(&k, &g);
        Ok(())
    }

    fn xpby(&mut self, x: V, c: Coef, y: V) -> ComputeResult<()> {
        let k = self.k.xpby.clone();
        let (idx, _) = Self::coef_words(c);
        let scal = self.scal.buffer().clone();
        let g = if let Some(g) = self.binds.get(&Key::Xpby(x, c, y)) {
            g.clone()
        } else {
            let u = self.uniform([self.n as u32, idx, 0, 0]);
            let g = bind(
                self.cx.gpu(),
                &k,
                &u,
                &[
                    self.vec(x).binding(),
                    scal.as_entire_binding(),
                    self.vec(y).binding(),
                ],
            );
            self.binds.insert(Key::Xpby(x, c, y), g.clone());
            g
        };
        self.launch(&k, &g);
        Ok(())
    }

    fn dots(&mut self, step: Step, pairs: &[(V, V)]) -> ComputeResult<()> {
        assert!((1..=3).contains(&pairs.len()), "1 to 3 dots");
        let np = pairs.len();
        let (kp, kf) = (self.k.partials[np - 1].clone(), self.k.fin[np - 1].clone());
        let res: Vec<V> = pairs.iter().flat_map(|&(a, b)| [a, b]).collect();
        let part = self.part.buffer().clone();
        let words = [self.n as u32, self.groups, self.chunk, 0];
        let g = self.group(Key::Dots(pairs.to_vec()), &kp, words, &res, &[&part]);
        self.cx.dispatch(&kp, &[&g], [self.groups, 1, 1]);
        let (scal, stat, hist) = (
            self.scal.buffer().clone(),
            self.stat.buffer().clone(),
            self.hist.buffer().clone(),
        );
        let fwords = [self.groups, step as u32, 0, self.hist.len() as u32];
        let g = self.group(
            Key::Final(step, pairs.len()),
            &kf,
            fwords,
            &[],
            &[&part, &scal, &stat, &hist],
        );
        self.cx.dispatch(&kf, &[&g], [1, 1, 1]);
        Ok(())
    }

    fn request(&mut self) -> ComputeResult<Pending> {
        let gpu = self.cx.gpu_arc();
        gpu.poll()?;
        let scal_bytes = (slot::COUNT * size_of::<R>()) as u64;
        let bytes = scal_bytes + 16;
        crate::gpu::count_buffer();
        let staging = {
            // On a device destroyed since the last poll, creation and mapping raise
            // validation errors (a panic in the default handler); the scope discards them,
            // and the loss is reported by the next poll.
            let _scope = gpu.device().push_error_scope(wgpu::ErrorFilter::Validation);
            gpu.device().create_buffer(&wgpu::BufferDescriptor {
                label: Some("pcg state readback"),
                size: bytes,
                usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };
        self.cx
            .copy_buffer(self.scal.buffer(), 0, &staging, 0, scal_bytes);
        self.cx
            .copy_buffer(self.stat.buffer(), 0, &staging, scal_bytes, 16);
        self.cx.submit();
        let flag = Arc::new(AtomicU8::new(PENDING));
        {
            let _scope = gpu.device().push_error_scope(wgpu::ErrorFilter::Validation);
            let done = Arc::clone(&flag);
            staging.map_async(wgpu::MapMode::Read, .., move |r| {
                done.store(if r.is_ok() { MAPPED } else { FAILED }, Ordering::Release);
            });
        }
        Ok(Pending {
            staging,
            submission: self.cx.last_submission(),
            flag,
        })
    }

    fn wait(&mut self, pending: Pending, ctx: &JobCtx) -> ComputeResult<PcgState> {
        let gpu = self.cx.gpu_arc();
        loop {
            match pending.flag.load(Ordering::Acquire) {
                MAPPED => break,
                FAILED => {
                    gpu.poll()?;
                    return Err(GpuError::Map(wgpu::BufferAsyncError).into());
                }
                _ => {}
            }
            ctx.checkpoint()?;
            gpu.poll()?;
            if pending.flag.load(Ordering::Acquire) != PENDING {
                continue;
            }
            match gpu.device().poll(wgpu::PollType::Wait {
                submission_index: pending.submission.clone(),
                timeout: Some(WAIT_SLICE),
            }) {
                Ok(_) | Err(wgpu::PollError::Timeout) => {}
                Err(e) => return Err(GpuError::Poll(e.to_string()).into()),
            }
        }
        let scal_bytes = slot::COUNT * size_of::<R>();
        let (scal, stat) = {
            let view = pending
                .staging
                .get_mapped_range(..)
                .map_err(|_| GpuError::Map(wgpu::BufferAsyncError))?;
            let scal: Vec<R> = bytemuck::pod_collect_to_vec(&view[..scal_bytes]);
            let stat: Vec<u32> = bytemuck::pod_collect_to_vec(&view[scal_bytes..scal_bytes + 16]);
            (scal, stat)
        };
        pending.staging.unmap();
        Ok(PcgState {
            status: Status::from_code(stat[0]),
            iterations: stat[1],
            rr: scal[slot::RR].to_f64(),
            bb: scal[slot::BB].to_f64(),
        })
    }

    fn history(&mut self, k: u32, _ctx: &JobCtx) -> ComputeResult<Vec<f64>> {
        self.cx.submit();
        let gpu = self.cx.gpu_arc();
        let len = (u64::from(k) + 1).min(self.hist.len());
        let v = self.hist.read_range(&gpu, 0..len).wait()?;
        Ok(v.into_iter().map(GpuReal::to_f64).collect())
    }
}
