//! The GPU path of [`sample`](super::sample): one WGSL tape interpreter (`sdf_eval.wgsl`) with
//! three entry points, created once per [`GpuEvaluator`]. A graph only fills buffers (ops,
//! f32 parameters), so neither a new graph nor a parameter edit creates a pipeline.
//!
//! **Precision** (design note §3.4, ADR-004): f32. Coordinates are rebased to a centre chosen
//! in f64 (the request's centre for `sample`): the query register holds `p − c`, transforms
//! that read the query point get their translation rewritten to `t + M·c` in f64, and
//! primitives that read the query point directly read an extra register holding `q + c`.
//!
//! **Sampled grids** (IMP-12): every grid of the tape is laid out in one storage buffer
//! (binding 5, `SampledGrid::gpu_words`); a grid op carries its header offset in `b` and its 15
//! f32 parameters (origin rebased in f64, `1/h`, cells, scale, offset, kind, `h`, Lipschitz
//! bound, value range, smallest face value) at `param`.

use std::collections::VecDeque;
use std::sync::Arc;

use amg_compute::ComputeError;
use amg_compute::f16;
use amg_compute::gpu::{ComputeCtx, GpuVec, Kernel};
use amg_compute::grid::BrickCoord;
use amg_core::Point3;
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, GpuError, Readback};

use super::{BRICK_SAMPLES, CellBox, Class, Engine, Plan};
use crate::graph::{OpCode, Tape};
use crate::grid::SampledGrid;
use crate::{Backend, ImplicitError, ImplicitResult, SdfGraph};

/// Scalar registers of the GPU interpreter (`rs` / `ri` in the shader).
pub const GPU_SCALAR_REGS: u16 = 32;
/// Point registers of the GPU interpreter, including the query point and the rebasing
/// register (`rp` / `rb` in the shader).
pub const GPU_POINT_REGS: u16 = 16;

const SHADER: &str = include_str!("sdf_eval.wgsl");
/// `u32` words per brick in the sample output (two f16 per word, the last one padded).
const BRICK_WORDS: usize = BRICK_SAMPLES.div_ceil(2);
/// Boxes per `classify` dispatch.
const CLASSIFY_BATCH: usize = 1 << 18;
/// Bricks per `sample_bricks` dispatch (12 MB of output).
const SAMPLE_BATCH: usize = 8192;
/// Points per `eval_points` dispatch.
const POINT_BATCH: usize = 1 << 20;
/// Dispatches in flight before the oldest readback is awaited.
const IN_FLIGHT: usize = 4;

/// Uniform of `sdf_eval.wgsl` (48 bytes, WGSL uniform layout).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    origin: [f32; 3],
    h: f32,
    n_ops: u32,
    out_reg: u32,
    count: u32,
    band: f32,
    inv_h: f32,
    clamp_v: f32,
    pad: [u32; 2],
}

/// The shader's op code of a tape op; `None` for ops the GPU cannot run (mesh SDFs and,
/// until a GPU path exists, the IMP-06 lattice ops and the IMP-16 expression and image
/// fields).
fn gpu_code(c: OpCode) -> Option<u32> {
    Some(match c {
        OpCode::Xform => 0,
        OpCode::Sphere => 1,
        OpCode::Box => 2,
        OpCode::Cylinder => 3,
        OpCode::Capsule => 4,
        OpCode::Cone => 5,
        OpCode::Torus => 6,
        OpCode::HalfSpace => 7,
        OpCode::Scale => 8,
        OpCode::Min => 9,
        OpCode::Max => 10,
        OpCode::SMin => 11,
        OpCode::SMax => 12,
        OpCode::Neg => 13,
        OpCode::SubC => 14,
        OpCode::Sub => 15,
        OpCode::ShellC => 16,
        OpCode::Shell => 17,
        OpCode::Ramp => 18,
        OpCode::Grid => 19,
        OpCode::MeshSdf
        | OpCode::MeshUnsigned
        | OpCode::Tpms
        | OpCode::Strut
        | OpCode::Beams
        | OpCode::FieldExpr
        | OpCode::Image
        | OpCode::MapTpms
        | OpCode::MapEmpty => {
            return None;
        }
    })
}

/// A tape rewritten for the GPU: rebased to `centre`, f32 parameters.
#[derive(Clone, Debug)]
pub(crate) struct GpuTape {
    /// Per op: `[code, dst | a << 16, b, param]`.
    pub(crate) ops: Vec<[u32; 4]>,
    pub(crate) params: Vec<f32>,
    pub(crate) out: u32,
    /// The grids of the tape and their first word in the grid buffer.
    pub(crate) grids: Vec<(Arc<SampledGrid>, u32)>,
}

impl GpuTape {
    pub(crate) fn new(tape: &Tape, centre: Point3) -> ImplicitResult<GpuTape> {
        if tape.scalar_registers() > GPU_SCALAR_REGS {
            return Err(ImplicitError::TapeTooLarge(u32::from(GPU_SCALAR_REGS)));
        }
        let mut params = tape.params().to_vec();
        // The extra register for primitives that read the query point.
        let abs_reg = tape.point_registers();
        let mut needs_abs = false;
        // Which physical point registers hold the query point right now (the allocator reuses
        // register 0 once the query point is dead).
        let mut is_query = vec![false; usize::from(abs_reg)];
        if let Some(q) = is_query.first_mut() {
            *q = true;
        }
        let mut ops = Vec::with_capacity(tape.ops().len() + 1);
        // Grid payload index → its position in `grids`.
        let mut grids: Vec<(Arc<SampledGrid>, u32)> = Vec::new();
        let mut grid_slot: Vec<Option<usize>> = vec![None; tape.grids().len()];
        let mut grid_words = 0u64;
        for op in tape.ops() {
            let code = gpu_code(op.code).ok_or_else(|| {
                ImplicitError::Gpu(
                    "mesh SDF, lattice, field expression and image nodes run on the CPU only (bake mesh SDFs: SdfGraph::with_baked_meshes; fields: SampledGrid::bake)"
                        .to_owned(),
                )
            })?;
            let (dst_pt, a_pt, _) = op.code.kinds();
            let mut a = u32::from(op.a);
            if op.code == OpCode::Grid {
                let gi = op.param as usize;
                let g = &tape.grids()[gi];
                let slot = match grid_slot[gi] {
                    Some(k) => k,
                    None => {
                        let at = u32::try_from(grid_words).map_err(|_| {
                            ImplicitError::Gpu("grids exceed the GPU buffer index range".to_owned())
                        })?;
                        grid_words += g.gpu_words().len() as u64;
                        grids.push((g.clone(), at));
                        grid_slot[gi] = Some(grids.len() - 1);
                        grids.len() - 1
                    }
                };
                // A grid reading the query point gets its origin rebased instead.
                let base = if is_query[usize::from(op.a)] {
                    centre
                } else {
                    Point3::ZERO
                };
                let o = params.len() as u32;
                params.extend_from_slice(&g.gpu_params(base));
                ops.push([code, u32::from(op.dst) | (a << 16), grids[slot].1, o]);
                continue;
            }
            if a_pt && is_query[usize::from(op.a)] {
                if op.code == OpCode::Xform {
                    // M·(q + c) + t = M·q + (t + M·c).
                    let o = op.param as usize;
                    let m: [f64; 9] = std::array::from_fn(|i| params[o + i]);
                    for i in 0..3 {
                        params[o + 9 + i] +=
                            m[i] * centre.x + m[3 + i] * centre.y + m[6 + i] * centre.z;
                    }
                } else {
                    a = u32::from(abs_reg);
                    needs_abs = true;
                }
            }
            if dst_pt {
                is_query[usize::from(op.dst)] = false;
            }
            ops.push([
                code,
                u32::from(op.dst) | (a << 16),
                u32::from(op.b),
                op.param,
            ]);
        }
        let point_regs = tape.point_registers() + u16::from(needs_abs);
        if point_regs > GPU_POINT_REGS {
            return Err(ImplicitError::TapeTooLarge(u32::from(GPU_POINT_REGS)));
        }
        if needs_abs {
            let o = params.len() as u32;
            params.extend_from_slice(&[
                1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, centre.x, centre.y, centre.z, 1.0,
            ]);
            ops.insert(0, [0, u32::from(abs_reg), 0, o]);
        }
        let mut params: Vec<f32> = params.iter().map(|&v| v as f32).collect();
        if params.is_empty() {
            params.push(0.0);
        }
        if grid_words > u64::from(u32::MAX) {
            return Err(ImplicitError::Gpu(
                "grids exceed the GPU buffer index range".to_owned(),
            ));
        }
        Ok(GpuTape {
            ops,
            params,
            out: u32::from(tape.output()),
            grids,
        })
    }
}

/// Shared GPU state: the three pipelines of the interpreter, created once; graphs only change
/// buffers.
pub struct GpuEvaluator {
    gpu: Arc<Gpu>,
    classify: Kernel,
    sample: Kernel,
    points: Kernel,
    pipelines_created: u32,
}

impl std::fmt::Debug for GpuEvaluator {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GpuEvaluator")
            .field("adapter", &self.gpu.info().name)
            .field("pipelines_created", &self.pipelines_created)
            .finish_non_exhaustive()
    }
}

fn compute_err(e: ComputeError) -> ImplicitError {
    match e {
        ComputeError::Cancelled(c) => ImplicitError::Cancelled(c),
        e => ImplicitError::Gpu(e.to_string()),
    }
}

fn gpu_err(e: GpuError) -> ImplicitError {
    ImplicitError::Gpu(e.to_string())
}

impl GpuEvaluator {
    /// Compiles the interpreter's pipelines (through the device's pipeline cache). Takes the
    /// shared handle because dispatch contexts keep one.
    ///
    /// # Errors
    /// [`ImplicitError::Gpu`] when the shader does not compile or the device is lost.
    pub fn new(gpu: &Arc<Gpu>) -> ImplicitResult<Self> {
        let k = |label: &str, entry: &str| {
            Kernel::new(gpu, label, SHADER, entry, &[]).map_err(compute_err)
        };
        Ok(GpuEvaluator {
            gpu: Arc::clone(gpu),
            classify: k("implicit classify", "classify")?,
            sample: k("implicit sample bricks", "sample_bricks")?,
            points: k("implicit eval points", "eval_points")?,
            pipelines_created: 3,
        })
    }

    /// Pipelines this evaluator created (test hook: sampling, parameter edits and new graphs
    /// create none).
    pub fn pipelines_created(&self) -> u32 {
        self.pipelines_created
    }

    /// The device.
    pub fn gpu(&self) -> &Arc<Gpu> {
        &self.gpu
    }

    /// True when `g` can run on the GPU: no mesh SDF or lattice node (sampled grids run; bake
    /// mesh SDFs with [`SdfGraph::with_baked_meshes`]) and a tape within
    /// [`GPU_SCALAR_REGS`] / [`GPU_POINT_REGS`].
    pub fn supports(&self, g: &SdfGraph) -> bool {
        GpuTape::new(g.tape(), Point3::ZERO).is_ok()
    }

    /// f32 values of `g` at `points` (rebased to the centre of `g`'s bounds). Blocks: job
    /// threads only.
    ///
    /// # Errors
    /// As `sample` with `Backend::Gpu`.
    pub fn eval_points(
        &self,
        g: &SdfGraph,
        points: &[Point3],
        ctx: &JobCtx,
    ) -> ImplicitResult<Vec<f32>> {
        let b = g.bounds();
        let centre = if !b.is_empty() && b.min.is_finite() && b.max.is_finite() {
            b.center()
        } else {
            Point3::ZERO
        };
        let tape = self.upload(&GpuTape::new(g.tape(), centre)?)?;
        let mut cx = ComputeCtx::new(Arc::clone(&self.gpu), "implicit eval points");
        let mut out = Vec::with_capacity(points.len());
        let mut pending = VecDeque::new();
        for chunk in points.chunks(POINT_BATCH) {
            ctx.checkpoint()?;
            let words: Vec<u32> = chunk
                .iter()
                .flat_map(|p| {
                    let q = *p - centre;
                    [
                        (q.x as f32).to_bits(),
                        (q.y as f32).to_bits(),
                        (q.z as f32).to_bits(),
                        0,
                    ]
                })
                .collect();
            let prm = Params {
                n_ops: tape.n_ops,
                out_reg: tape.out,
                count: chunk.len() as u32,
                ..Params::default()
            };
            pending.push_back(self.launch(
                &mut cx,
                &self.points,
                &prm,
                &tape,
                &words,
                chunk.len(),
            )?);
            if pending.len() >= IN_FLIGHT {
                drain_one(&mut pending, &mut out)?;
            }
        }
        while !pending.is_empty() {
            drain_one(&mut pending, &mut out)?;
        }
        Ok(out.into_iter().map(f32::from_bits).collect())
    }

    fn upload(&self, t: &GpuTape) -> ImplicitResult<UploadedTape> {
        let words: Vec<u32> = t.ops.iter().flatten().copied().collect();
        let mut grid: Vec<u32> = Vec::new();
        for (g, at) in &t.grids {
            debug_assert_eq!(grid.len(), *at as usize);
            grid.extend_from_slice(g.gpu_words());
        }
        if grid.is_empty() {
            grid.push(0);
        }
        Ok(UploadedTape {
            ops: GpuVec::from_slice(&self.gpu, "implicit tape ops", &words).map_err(compute_err)?,
            params: GpuVec::from_slice(&self.gpu, "implicit tape params", &t.params)
                .map_err(compute_err)?,
            grid: GpuVec::from_slice(&self.gpu, "implicit grids", &grid).map_err(compute_err)?,
            n_ops: t.ops.len() as u32,
            out: t.out,
        })
    }

    /// Records one dispatch of `k` over `n` threads reading `input` and starts reading its
    /// `n` output words back.
    fn launch(
        &self,
        cx: &mut ComputeCtx,
        k: &Kernel,
        prm: &Params,
        tape: &UploadedTape,
        input: &[u32],
        n: usize,
    ) -> ImplicitResult<Readback<u32>> {
        let input = GpuVec::from_slice(&self.gpu, "implicit input", input).map_err(compute_err)?;
        let out =
            GpuVec::<u32>::zeroed(&self.gpu, "implicit output", n as u64).map_err(compute_err)?;
        let slot = cx.uniform(prm);
        let bind = k.bind_group(
            &self.gpu,
            0,
            &[
                cx.uniform_binding(slot),
                tape.ops.binding(),
                tape.params.binding(),
                input.binding(),
                out.binding(),
                tape.grid.binding(),
            ],
        );
        cx.dispatch_1d(k, &[&bind], n as u64);
        cx.submit();
        Ok(out.read(&self.gpu))
    }

    /// The engine of `sample` for `g` on this device.
    pub(crate) fn engine(&self, g: &SdfGraph, plan: &Plan) -> ImplicitResult<GpuEngine<'_>> {
        let tape = self.upload(&GpuTape::new(g.tape(), plan.centre)?)?;
        let rel = plan.origin - plan.centre;
        let half = (plan.centre - plan.origin).abs().max_element();
        Ok(GpuEngine {
            ev: self,
            tape,
            origin: [rel.x as f32, rel.y as f32, rel.z as f32],
            // f32 slack on top of the shader's own widening.
            band: (plan.band + 1e-5 * (1.0 + half) + 1e-3 * plan.h) as f32,
        })
    }
}

fn drain_one(pending: &mut VecDeque<Readback<u32>>, out: &mut Vec<u32>) -> ImplicitResult<()> {
    if let Some(rb) = pending.pop_front() {
        out.extend(rb.wait().map_err(gpu_err)?);
    }
    Ok(())
}

struct UploadedTape {
    ops: GpuVec<u32>,
    params: GpuVec<f32>,
    grid: GpuVec<u32>,
    n_ops: u32,
    out: u32,
}

/// `sample` on the GPU for one graph.
pub(crate) struct GpuEngine<'a> {
    ev: &'a GpuEvaluator,
    tape: UploadedTape,
    origin: [f32; 3],
    band: f32,
}

impl GpuEngine<'_> {
    fn params(&self, plan: &Plan, count: usize) -> Params {
        Params {
            origin: self.origin,
            h: plan.h as f32,
            n_ops: self.tape.n_ops,
            out_reg: self.tape.out,
            count: count as u32,
            band: self.band,
            inv_h: (1.0 / plan.h) as f32,
            clamp_v: plan.clamp as f32,
            pad: [0; 2],
        }
    }

    fn ctx(&self, label: &str) -> ComputeCtx {
        ComputeCtx::new(Arc::clone(&self.ev.gpu), label)
    }
}

impl Engine for GpuEngine<'_> {
    fn classify(&self, plan: &Plan, boxes: &[CellBox], ctx: &JobCtx) -> ImplicitResult<Vec<Class>> {
        let mut cx = self.ctx("implicit classify");
        let mut codes = Vec::with_capacity(boxes.len());
        let mut pending = VecDeque::new();
        for chunk in boxes.chunks(CLASSIFY_BATCH) {
            ctx.checkpoint()?;
            let words: Vec<u32> = chunk
                .iter()
                .flat_map(|(lo, hi)| {
                    [
                        lo[0] as u32,
                        lo[1] as u32,
                        lo[2] as u32,
                        0,
                        hi[0] as u32,
                        hi[1] as u32,
                        hi[2] as u32,
                        0,
                    ]
                })
                .collect();
            let prm = self.params(plan, chunk.len());
            pending.push_back(self.ev.launch(
                &mut cx,
                &self.ev.classify,
                &prm,
                &self.tape,
                &words,
                chunk.len(),
            )?);
            if pending.len() >= IN_FLIGHT {
                drain_one(&mut pending, &mut codes)?;
            }
        }
        while !pending.is_empty() {
            drain_one(&mut pending, &mut codes)?;
        }
        Ok(codes.into_iter().map(Class::of_code).collect())
    }

    fn sample(&self, plan: &Plan, bricks: &[BrickCoord], ctx: &JobCtx) -> ImplicitResult<Vec<f16>> {
        let mut cx = self.ctx("implicit sample bricks");
        let mut words = Vec::with_capacity(bricks.len() * BRICK_WORDS);
        let mut pending = VecDeque::new();
        let n_batches = bricks.len().div_ceil(SAMPLE_BATCH).max(1);
        for (bi, chunk) in bricks.chunks(SAMPLE_BATCH).enumerate() {
            ctx.checkpoint()?;
            let input: Vec<u32> = chunk
                .iter()
                .flat_map(|b| {
                    let m = b.min_cell();
                    [m[0] as u32, m[1] as u32, m[2] as u32, 0]
                })
                .collect();
            let n = chunk.len() * BRICK_WORDS;
            let prm = self.params(plan, n);
            pending.push_back(self.ev.launch(
                &mut cx,
                &self.ev.sample,
                &prm,
                &self.tape,
                &input,
                n,
            )?);
            if pending.len() >= IN_FLIGHT {
                drain_one(&mut pending, &mut words)?;
            }
            ctx.progress((bi + 1) as f32 / n_batches as f32);
        }
        while !pending.is_empty() {
            drain_one(&mut pending, &mut words)?;
        }
        let mut out = Vec::with_capacity(bricks.len() * BRICK_SAMPLES);
        for brick in words.chunks_exact(BRICK_WORDS) {
            let halves = brick
                .iter()
                .flat_map(|w| [f16::from_bits(*w as u16), f16::from_bits((*w >> 16) as u16)]);
            out.extend(halves.take(BRICK_SAMPLES));
        }
        Ok(out)
    }

    fn backend(&self) -> Backend {
        Backend::Gpu
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GraphBuilder, Node, Primitive, Similarity};
    use amg_core::{Transform, Vec3};
    use amg_mesh::BoolOp;

    #[test]
    fn every_cpu_op_but_mesh_sdf_has_a_gpu_code() {
        use OpCode::*;
        let all = [
            Xform, Sphere, Box, Cylinder, Capsule, Cone, Torus, HalfSpace, MeshSdf, Scale, Min,
            Max, SMin, SMax, Neg, SubC, Sub, ShellC, Shell, Ramp, Grid,
        ];
        let codes: Vec<u32> = all.iter().filter_map(|c| gpu_code(*c)).collect();
        assert_eq!(codes, (0..20).collect::<Vec<u32>>());
    }

    #[test]
    fn primitives_reading_the_query_get_the_rebasing_register() {
        let mut b = GraphBuilder::new();
        let s = b.add(Node::Prim(Primitive::Sphere { r: 1.0 })).unwrap();
        let t = b.add(Node::Prim(Primitive::Sphere { r: 2.0 })).unwrap();
        let xf = Similarity {
            rigid: Transform::from_translation(Vec3::new(5.0, 0.0, 0.0)),
            scale: 1.0,
        };
        let t = b.add(Node::Xform { child: t, xf }).unwrap();
        let u = b
            .add(Node::Bool {
                op: BoolOp::Union,
                a: s,
                b: t,
                blend: 0.0,
            })
            .unwrap();
        let g = b.finish(u).unwrap();
        let c = Point3::new(1.0, 2.0, 3.0);
        let gt = GpuTape::new(g.tape(), c).unwrap();
        // Prologue: identity xform into the extra register with translation c.
        assert_eq!(gt.ops[0][0], 0);
        let abs = g.tape().point_registers();
        assert_eq!(gt.ops[0][1], u32::from(abs));
        // The un-transformed sphere reads it; the transform reads the rebased query.
        let sphere_ops: Vec<_> = gt.ops.iter().filter(|o| o[0] == 1).collect();
        assert!(sphere_ops.iter().any(|o| o[1] >> 16 == u32::from(abs)));
        let x = gt
            .ops
            .iter()
            .find(|o| o[0] == 0 && o[1] >> 16 == 0 && o[1] & 0xffff != u32::from(abs));
        let x = x.unwrap();
        let o = x[3] as usize;
        // Inverse translation −5 on x, plus M·c = c.
        assert!((f64::from(gt.params[o + 9]) - (-5.0 + 1.0)).abs() < 1e-6);
        assert!((f64::from(gt.params[o + 10]) - 2.0).abs() < 1e-6);
    }
}
