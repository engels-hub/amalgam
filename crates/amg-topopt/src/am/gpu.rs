//! GPU layer sweep of the AM filter (GEN-06): the CPU filter's arithmetic in WGSL, one
//! dispatch per layer forward and two per layer for the adjoint, on a layer-major copy of the
//! field.
//!
//! **Precision.** The kernels are f32 on every device. WGSL's `exp` and `log` have no f64
//! overloads (naga and the Vulkan GLSL.std.450 set define them for 16/32-bit floats only), and
//! the smooth maximum needs both. The scaled form (module docs of [`crate::am`]) keeps every
//! intermediate in range, so f32 stays within about 1e-6 of the CPU f64 filter (Done-when 1).
//!
//! Device work runs under the GEN-03 error scopes: a lost device is [`TopoptError::Gpu`],
//! never a panic.

use std::sync::Arc;

use amg_compute::gpu::{ComputeCtx, GpuVec, Kernel};
use amg_compute::precision::Precision;
use amg_jobs::JobCtx;
use amg_jobs::gpu::Gpu;

use super::{AmFilter, SMAX_P, SMIN_EPS};
use crate::fe::gpu::{gpu_err, guarded};
use crate::grid::{Cell, GridFrame};
use crate::{AxisDir, TopoptError};

/// Shared declarations: parameters (`layer, nu, nv, l` then `q, P − Q, P / Q, ε` as f32 bits)
/// and the scaled smooth maximum.
const COMMON: &str = r"
struct Params { layer: u32, nu: u32, nv: u32, l: u32, q: f32, pmq: f32, pq: f32, eps: f32 }
@group(0) @binding(0) var<uniform> prm: Params;

fn pow40(t: f32) -> f32 {
    let t2 = t * t;
    let t4 = t2 * t2;
    let t8 = t4 * t4;
    let t16 = t8 * t8;
    let t32 = t16 * t16;
    return t32 * t8;
}

fn pow39(t: f32) -> f32 {
    let t2 = t * t;
    let t4 = t2 * t2;
    let t8 = t4 * t4;
    let t16 = t8 * t8;
    let t32 = t16 * t16;
    return ((t32 * t4) * t2) * t;
}

// (smax, m, s) of a stencil (centre, left, right, front, back); zeros when all are <= 0.
fn smax_parts(c: f32, l: f32, r: f32, f: f32, b: f32) -> vec3<f32> {
    let m = max(max(max(max(c, l), r), f), b);
    if (!(m > 0.0)) {
        return vec3<f32>(0.0, 0.0, 0.0);
    }
    let s = pow40(c / m) + (pow40(l / m) + pow40(r / m)) + (pow40(f / m) + pow40(b / m));
    let sm = m * exp((prm.pmq * log(m) + log(s)) / prm.q);
    return vec3<f32>(sm, m, s);
}
";

/// Stencil gather from a layer starting at `base`, in-plane position `p`.
const STENCIL: &str = r"
fn stencil_of(base: u32, p: u32) -> vec3<f32> {
    let nu = prm.nu;
    let iu = p % nu;
    let iv = p / nu;
    let c = xi[base + p];
    var l = 0.0;
    var r = 0.0;
    var f = 0.0;
    var b = 0.0;
    if (iu > 0u) { l = xi[base + p - 1u]; }
    if (iu + 1u < nu) { r = xi[base + p + 1u]; }
    if (iv > 0u) { f = xi[base + p - nu]; }
    if (iv + 1u < prm.nv) { b = xi[base + p + nu]; }
    return smax_parts(c, l, r, f, b);
}
";

fn forward_wgsl() -> String {
    format!(
        "{COMMON}
@group(0) @binding(1) var<storage, read> design: array<u32>;
@group(0) @binding(2) var<storage, read> x: array<f32>;
@group(0) @binding(3) var<storage, read_write> xi: array<f32>;
{STENCIL}
@compute @workgroup_size(WG)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {{
    let p = amg_linear_id(gid, nwg);
    if (p >= prm.l) {{
        return;
    }}
    let i = prm.layer * prm.l + p;
    let xv = x[i];
    if (prm.layer == 0u || design[i] == 0u) {{
        xi[i] = xv;
        return;
    }}
    let s = stencil_of((prm.layer - 1u) * prm.l, p).x;
    let d = xv - s;
    xi[i] = 0.5 * (xv + s - sqrt(d * d + prm.eps) + sqrt(prm.eps));
}}
"
    )
}

/// Adjoint part A for layer `layer`: ∂f/∂x of its cells and each design cell's weight on its
/// stencil (`coef`, `scale`: one layer).
fn adjoint_cells_wgsl() -> String {
    format!(
        "{COMMON}
@group(0) @binding(1) var<storage, read> design: array<u32>;
@group(0) @binding(2) var<storage, read> x: array<f32>;
@group(0) @binding(3) var<storage, read> xi: array<f32>;
@group(0) @binding(4) var<storage, read> lam: array<f32>;
@group(0) @binding(5) var<storage, read_write> dx: array<f32>;
@group(0) @binding(6) var<storage, read_write> coef: array<f32>;
@group(0) @binding(7) var<storage, read_write> scale: array<f32>;
{STENCIL}
@compute @workgroup_size(WG)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {{
    let p = amg_linear_id(gid, nwg);
    if (p >= prm.l) {{
        return;
    }}
    let i = prm.layer * prm.l + p;
    if (prm.layer == 0u || design[i] == 0u) {{
        dx[i] = lam[i];
        coef[p] = 0.0;
        scale[p] = 0.0;
        return;
    }}
    let st = stencil_of((prm.layer - 1u) * prm.l, p);
    let d = x[i] - st.x;
    let t = d / sqrt(d * d + prm.eps);
    dx[i] = lam[i] * 0.5 * (1.0 - t);
    if (st.y > 0.0) {{
        coef[p] = lam[i] * 0.5 * (1.0 + t) * prm.pq * st.x / (st.y * st.z);
    }} else {{
        coef[p] = 0.0;
    }}
    scale[p] = st.y;
}}
"
    )
}

/// Adjoint part B: λ of layer `layer − 1` gathers from the cells of `layer` above it.
fn adjoint_gather_wgsl() -> String {
    format!(
        "{COMMON}
@group(0) @binding(1) var<storage, read> xi: array<f32>;
@group(0) @binding(2) var<storage, read> coef: array<f32>;
@group(0) @binding(3) var<storage, read> scale: array<f32>;
@group(0) @binding(4) var<storage, read_write> lam: array<f32>;

fn term(e: u32, xq: f32) -> f32 {{
    let c = coef[e];
    if (c == 0.0) {{
        return 0.0;
    }}
    return c * pow39(xq / scale[e]);
}}

@compute @workgroup_size(WG)
fn main(@builtin(global_invocation_id) gid: vec3<u32>, @builtin(num_workgroups) nwg: vec3<u32>) {{
    let q = amg_linear_id(gid, nwg);
    if (q >= prm.l) {{
        return;
    }}
    let nu = prm.nu;
    let iu = q % nu;
    let iv = q / nu;
    let j = (prm.layer - 1u) * prm.l + q;
    let xq = xi[j];
    var acc = term(q, xq);
    if (iu > 0u) {{ acc += term(q - 1u, xq); }}
    if (iu + 1u < nu) {{ acc += term(q + 1u, xq); }}
    if (iv > 0u) {{ acc += term(q - nu, xq); }}
    if (iv + 1u < prm.nv) {{ acc += term(q + nu, xq); }}
    lam[j] = lam[j] + acc;
}}
"
    )
}

/// Elements per readback chunk (bounds the host-visible staging).
const READ_CHUNK: u64 = 1 << 22;

fn read(gpu: &Gpu, cx: &mut ComputeCtx, v: &GpuVec<f32>) -> Result<Vec<f32>, TopoptError> {
    cx.submit();
    let n = v.len();
    let mut out = Vec::with_capacity(n as usize);
    let mut start = 0;
    while start < n {
        let end = (start + READ_CHUNK).min(n);
        out.extend(
            v.read_range(gpu, start..end)
                .wait()
                .map_err(|e| TopoptError::Gpu(e.to_string()))?,
        );
        start = end;
    }
    Ok(out)
}

/// The AM filter on a device (f32). The printed densities of the last [`GpuAmFilter::apply`]
/// stay on the device for [`GpuAmFilter::apply_adjoint`].
pub struct GpuAmFilter {
    host: AmFilter,
    gpu: Arc<Gpu>,
    cx: ComputeCtx,
    forward: Kernel,
    cells_k: Kernel,
    gather_k: Kernel,
    design: GpuVec<u32>,
    x: GpuVec<f32>,
    xi: GpuVec<f32>,
    lam: GpuVec<f32>,
    dx: GpuVec<f32>,
    coef: GpuVec<f32>,
    scale: GpuVec<f32>,
    /// True once `apply` ran (the adjoint needs its printed densities).
    applied: bool,
}

impl std::fmt::Debug for GpuAmFilter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GpuAmFilter")
            .field("build", &self.host.build())
            .field("elements", &self.host.len())
            .field("adapter", &self.gpu.info().name)
            .finish_non_exhaustive()
    }
}

impl GpuAmFilter {
    /// Compiles the kernels and allocates 7 per-element buffers (≈ 28 bytes per element).
    ///
    /// # Errors
    /// As [`AmFilter::new`]; [`TopoptError::Gpu`] when a kernel does not compile or the
    /// device is lost; [`TopoptError::OutOfMemory`] for a buffer beyond the binding limit.
    pub fn new(
        gpu: Arc<Gpu>,
        frame: &GridFrame,
        cells: &[Cell],
        build: AxisDir,
    ) -> Result<GpuAmFilter, TopoptError> {
        let host = AmFilter::new(frame, cells, build)?;
        let (_, nu, nv, design) = host.layout();
        let n = design.len() as u64;
        let l = (nu * nv) as u64;
        let flags: Vec<u32> = design.iter().map(|d| u32::from(*d)).collect();
        let g = &*gpu;
        let built = guarded(g, || {
            let kernel = |label: &str, src: String| {
                Kernel::with_precision(g, label, &src, "main", &[], Precision::F32).map_err(gpu_err)
            };
            let vec = |label: &str, len: u64| GpuVec::<f32>::zeroed(g, label, len).map_err(gpu_err);
            let design = GpuVec::<u32>::zeroed(g, "am design", n).map_err(gpu_err)?;
            design.write(g, 0, &flags);
            Ok((
                kernel("am forward", forward_wgsl())?,
                kernel("am adjoint cells", adjoint_cells_wgsl())?,
                kernel("am adjoint gather", adjoint_gather_wgsl())?,
                design,
                [
                    vec("am x", n)?,
                    vec("am printed", n)?,
                    vec("am lambda", n)?,
                    vec("am dx", n)?,
                    vec("am coef", l)?,
                    vec("am scale", l)?,
                ],
            ))
        })?;
        let (forward, cells_k, gather_k, design, [x, xi, lam, dx, coef, scale]) = built;
        Ok(GpuAmFilter {
            host,
            cx: ComputeCtx::new(Arc::clone(&gpu), "am filter"),
            gpu,
            forward,
            cells_k,
            gather_k,
            design,
            x,
            xi,
            lam,
            dx,
            coef,
            scale,
            applied: false,
        })
    }

    /// The host filter with the same layout.
    pub fn host(&self) -> &AmFilter {
        &self.host
    }

    fn params(&self, layer: usize) -> [u32; 8] {
        let (_, nu, nv, _) = self.host.layout();
        let q = self.host.q;
        [
            layer as u32,
            nu as u32,
            nv as u32,
            (nu * nv) as u32,
            (q as f32).to_bits(),
            ((SMAX_P - q) as f32).to_bits(),
            ((SMAX_P / q) as f32).to_bits(),
            (SMIN_EPS as f32).to_bits(),
        ]
    }

    fn check(&self, lens: &[usize]) -> Result<(), TopoptError> {
        if lens.iter().any(|l| *l != self.host.len()) {
            return Err(TopoptError::Invalid(format!(
                "AM filter: field lengths {lens:?} for {} elements",
                self.host.len()
            )));
        }
        Ok(())
    }

    /// Printed densities `out` of `x` (per element). Cancel is checked between layers'
    /// submissions and while waiting.
    ///
    /// # Errors
    /// [`TopoptError::Invalid`] for wrong lengths, [`TopoptError::Gpu`] on device loss,
    /// [`TopoptError::Cancelled`].
    pub fn apply(&mut self, x: &[f32], out: &mut [f32], ctx: &JobCtx) -> Result<(), TopoptError> {
        self.check(&[x.len(), out.len()])?;
        self.applied = false;
        let xl = self.host.gather_f32(x);
        let (layers, nu, nv, _) = self.host.layout();
        let l = (nu * nv) as u64;
        let gpu = Arc::clone(&self.gpu);
        let printed = guarded(&gpu, || {
            self.x.write(&gpu, 0, &xl);
            for layer in 0..layers {
                let prm = self.params(layer);
                let slot = self.cx.uniform(&prm);
                let bg = self.forward.bind_group(
                    &gpu,
                    0,
                    &[
                        self.cx.uniform_binding(slot),
                        self.design.binding(),
                        self.x.binding(),
                        self.xi.binding(),
                    ],
                );
                self.cx.dispatch_1d(&self.forward, &[&bg], l);
            }
            self.cx.finish(ctx).map_err(gpu_err)?;
            read(&gpu, &mut self.cx, &self.xi)
        })?;
        self.host.scatter_f32(&printed, out);
        self.applied = true;
        Ok(())
    }

    /// Adjoint of the last [`GpuAmFilter::apply`]: `d_out` = ∂f/∂(printed) → `d_x` = ∂f/∂x.
    ///
    /// # Errors
    /// As [`GpuAmFilter::apply`]; [`TopoptError::Invalid`] before the first `apply`.
    pub fn apply_adjoint(
        &mut self,
        d_out: &[f32],
        d_x: &mut [f32],
        ctx: &JobCtx,
    ) -> Result<(), TopoptError> {
        self.check(&[d_out.len(), d_x.len()])?;
        if !self.applied {
            return Err(TopoptError::Invalid(
                "AM filter adjoint before a forward pass".to_owned(),
            ));
        }
        let dl = self.host.gather_f32(d_out);
        let (layers, nu, nv, _) = self.host.layout();
        let l = (nu * nv) as u64;
        let gpu = Arc::clone(&self.gpu);
        let dx = guarded(&gpu, || {
            self.lam.write(&gpu, 0, &dl);
            for layer in (0..layers).rev() {
                let prm = self.params(layer);
                let slot = self.cx.uniform(&prm);
                let bg = self.cells_k.bind_group(
                    &gpu,
                    0,
                    &[
                        self.cx.uniform_binding(slot),
                        self.design.binding(),
                        self.x.binding(),
                        self.xi.binding(),
                        self.lam.binding(),
                        self.dx.binding(),
                        self.coef.binding(),
                        self.scale.binding(),
                    ],
                );
                self.cx.dispatch_1d(&self.cells_k, &[&bg], l);
                if layer == 0 {
                    break;
                }
                let bg = self.gather_k.bind_group(
                    &gpu,
                    0,
                    &[
                        self.cx.uniform_binding(slot),
                        self.xi.binding(),
                        self.coef.binding(),
                        self.scale.binding(),
                        self.lam.binding(),
                    ],
                );
                self.cx.dispatch_1d(&self.gather_k, &[&bg], l);
            }
            self.cx.finish(ctx).map_err(gpu_err)?;
            read(&gpu, &mut self.cx, &self.dx)
        })?;
        self.host.scatter_f32(&dx, d_x);
        Ok(())
    }

    /// Forward then adjoint (the device keeps the printed field between them): `out` and
    /// `d_x` from `x` and a `d_out` that does not depend on `out` (benchmarks, tests).
    ///
    /// # Errors
    /// As [`GpuAmFilter::apply`].
    pub fn apply_both(
        &mut self,
        x: &[f32],
        d_out: &[f32],
        out: &mut [f32],
        d_x: &mut [f32],
        ctx: &JobCtx,
    ) -> Result<(), TopoptError> {
        self.apply(x, out, ctx)?;
        self.apply_adjoint(d_out, d_x, ctx)
    }

    /// The device.
    pub fn gpu(&self) -> &Arc<Gpu> {
        &self.gpu
    }
}
