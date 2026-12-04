//! `H8Op<R>`: one level of the GPU voxel operator `A = P K P + d (I − P)` as a CMP-05
//! [`GridLevelOperator<R>`], so CMP-05's `Gmg` (Chebyshev–Jacobi smoothing, trilinear
//! transfers, CPU Cholesky on the coarsest level) and CMP-08's `pcg_gpu` run on it.
//!
//! The levels are not coarsened on the device: the host model ([`Model`](super::super::model))
//! already holds every level's moduli (re-averaged in f64, the CPU reference's numbers) and the
//! constraint projectors of every hierarchy (the GEN-14 "span of the constrained directions of
//! the active fine nodes in the trilinear support" rule), and uploads them. `coarsen` hands out
//! the next prepared level, `update` is a no-op (the caller writes the moduli), and `assemble`
//! returns the coarsest matrix the host assembled in f64 (`Level::assemble`).
//!
//! **Constraints and `Gmg`'s fixed mask** (GEN-14 open point). `Gmg`'s transfers know a per-DOF
//! fixed mask only. A DOF is marked fixed when its whole row and column of `P` vanish (inactive
//! and fully fixed nodes, the fixed axes of axis-aligned supports): exactly the decoupled rows
//! `Gmg` requires, so for axis-aligned constraints the cycle is the CPU reference's. Oblique
//! projectors (frictionless on a tilted face, pins) leave their DOFs unmasked: the operator
//! projects them on every level, and only the transfers skip the projection there, which
//! changes the preconditioner slightly but not the solution.

use std::sync::{Arc, Mutex, PoisonError};

use amg_compute::gpu::{ComputeCtx, GpuVec, Kernel};
use amg_compute::iter::GpuOperator;
use amg_compute::mg::GridLevelOperator;
use amg_compute::precision::GpuReal;
use amg_compute::sparse::SymCsr;
use amg_compute::{ComputeError, ComputeResult};
use amg_jobs::JobCtx;
use amg_jobs::gpu::{Gpu, wgpu};

use super::super::cpu::level::{Cons, FREE, Level, ZERO};
use super::wgsl;

/// Device data of one level of one hierarchy.
pub(super) struct LevelData<R: GpuReal> {
    pub nodes: [u32; 3],
    /// Cell moduli (shared by every hierarchy of the model).
    pub moduli: Arc<GpuVec<R>>,
    /// Unit-modulus `Ke` (576 values) and the mean node-block diagonal entry.
    ke: GpuVec<R>,
    proj: GpuVec<u32>,
    ptab: GpuVec<R>,
    fixed: GpuVec<u32>,
    params: wgpu::Buffer,
}

/// The levels of one hierarchy and the kernels.
pub(super) struct Hier<R: GpuReal> {
    pub levels: Vec<LevelData<R>>,
    /// The coarsest level's assembled matrix, prepared by the host before `Gmg::build` and
    /// before every `Gmg::update`, taken by [`GridLevelOperator::assemble`].
    pub coarse: Mutex<Option<SymCsr>>,
    apply: Kernel,
    diag: Kernel,
}

/// 16-byte uniform with the grid parameters (written through the queue, as amg-compute does:
/// mapping a buffer of a lost device panics inside wgpu).
fn params(gpu: &Gpu, nodes: [u32; 3]) -> wgpu::Buffer {
    let buffer = gpu.device().create_buffer(&wgpu::BufferDescriptor {
        label: Some("h8 params"),
        size: 16,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let n = nodes.iter().product::<u32>();
    let bytes: Vec<u8> = [nodes[0], nodes[1], nodes[2], n]
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .collect();
    gpu.queue().write_buffer(&buffer, 0, &bytes);
    buffer
}

/// `Gmg`'s fixed mask of a level: DOF `r` of node `n` is fixed when row and column `r` of
/// `P_n` vanish (always for [`ZERO`] nodes).
pub(super) fn fixed_mask(cons: &Cons) -> Vec<u32> {
    let mut out = vec![0u32; 3 * cons.proj.len()];
    for (n, &p) in cons.proj.iter().enumerate() {
        let flags = match p {
            FREE => [false; 3],
            ZERO => [true; 3],
            p => {
                let t = &cons.table[p as usize];
                [0, 1, 2].map(|r| (0..3).all(|k| t[3 * r + k] == 0.0 && t[3 * k + r] == 0.0))
            }
        };
        for (r, f) in flags.into_iter().enumerate() {
            out[3 * n + r] = u32::from(f);
        }
    }
    out
}

/// A device vector holding `data`, created empty and written through the queue: creating a
/// buffer mapped with its contents panics inside wgpu once the device is lost (Vulkan), a
/// queue write only raises an error the caller's scope captures.
pub(super) fn upload<T: GpuReal>(gpu: &Gpu, label: &str, data: &[T]) -> ComputeResult<GpuVec<T>> {
    let v = GpuVec::zeroed(gpu, label, data.len() as u64)?;
    v.write(gpu, 0, data);
    Ok(v)
}

/// [`upload`] for u32 data.
fn upload_u32(gpu: &Gpu, label: &str, data: &[u32]) -> ComputeResult<GpuVec<u32>> {
    let v = GpuVec::zeroed(gpu, label, data.len() as u64)?;
    v.write(gpu, 0, data);
    Ok(v)
}

fn to_r<R: GpuReal>(v: &[f64]) -> Vec<R> {
    v.iter().map(|&x| R::from_f64(x)).collect()
}

impl<R: GpuReal> LevelData<R> {
    /// Uploads the constraints of `cons` for `level`, with the level's moduli `moduli`.
    pub fn new(
        gpu: &Gpu,
        level: &Level,
        cons: &Cons,
        moduli: Arc<GpuVec<R>>,
    ) -> ComputeResult<Self> {
        let nodes = level.nodes.map(|n| n as u32);
        let mut ke: Vec<R> = to_r(&level.ke);
        // The node-block diagonal is the same for every local node of a box element.
        ke.push(R::from_f64(
            (level.ke[0] + level.ke[25] + level.ke[50]) / 3.0,
        ));
        let ptab: Vec<f64> = cons.table.iter().flatten().copied().collect();
        Ok(LevelData {
            nodes,
            moduli,
            ke: upload(gpu, "h8 ke", &ke)?,
            proj: upload_u32(gpu, "h8 projector index", &cons.proj)?,
            ptab: upload(gpu, "h8 projectors", &to_r::<R>(&ptab))?,
            fixed: upload_u32(gpu, "h8 fixed", &fixed_mask(cons))?,
            params: params(gpu, nodes),
        })
    }

    fn node_count(&self) -> u64 {
        self.nodes.iter().map(|&n| u64::from(n)).product()
    }
}

impl<R: GpuReal> Hier<R> {
    pub fn new(gpu: &Gpu, levels: Vec<LevelData<R>>, coarse: SymCsr) -> ComputeResult<Self> {
        Ok(Hier {
            levels,
            coarse: Mutex::new(Some(coarse)),
            apply: Kernel::with_precision(
                gpu,
                "h8 apply",
                &wgsl::h8_apply(),
                "main",
                &[],
                R::PRECISION,
            )?,
            diag: Kernel::with_precision(
                gpu,
                "h8 diagonal",
                &wgsl::h8_diagonal(),
                "main",
                &[],
                R::PRECISION,
            )?,
        })
    }

    /// Stores the coarsest matrix for the next `assemble`.
    pub fn set_coarse(&self, m: SymCsr) {
        *self.coarse.lock().unwrap_or_else(PoisonError::into_inner) = Some(m);
    }
}

/// Bind groups of the last few `(x, y)` pairs.
type BindEntries = Vec<(wgpu::Buffer, wgpu::Buffer, wgpu::BindGroup)>;

/// Bind groups kept per operator (PCG, the smoother, the residual and the λmax estimate use
/// a handful of vector pairs).
const BIND_CACHE: usize = 8;

/// One level of one hierarchy.
pub(super) struct H8Op<R: GpuReal> {
    hier: Arc<Hier<R>>,
    level: usize,
    gpu: Arc<Gpu>,
    binds: Mutex<BindEntries>,
}

impl<R: GpuReal> H8Op<R> {
    pub fn new(gpu: Arc<Gpu>, hier: Arc<Hier<R>>, level: usize) -> Self {
        H8Op {
            hier,
            level,
            gpu,
            binds: Mutex::new(Vec::new()),
        }
    }

    /// Drops the cached bind groups (they keep the vectors of earlier solves alive).
    pub fn release_bindings(&self) {
        self.binds
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clear();
    }

    fn data(&self) -> &LevelData<R> {
        &self.hier.levels[self.level]
    }

    /// Bindings 0–4 (parameters, moduli, projectors, `Ke`) and `extra` from binding 5.
    fn bind(&self, k: &Kernel, extra: &[&GpuVec<R>]) -> wgpu::BindGroup {
        let d = self.data();
        let mut res = vec![
            d.params.as_entire_binding(),
            d.moduli.binding(),
            d.proj.binding(),
            d.ptab.binding(),
            d.ke.binding(),
        ];
        res.extend(extra.iter().map(|v| v.binding()));
        k.bind_group(&self.gpu, 0, &res)
    }

    fn bind_xy(&self, x: &GpuVec<R>, y: &GpuVec<R>) -> wgpu::BindGroup {
        let mut cache = self.binds.lock().unwrap_or_else(PoisonError::into_inner);
        if let Some((_, _, g)) = cache
            .iter()
            .find(|(bx, by, _)| bx == x.buffer() && by == y.buffer())
        {
            return g.clone();
        }
        let g = self.bind(&self.hier.apply, &[x, y]);
        if cache.len() == BIND_CACHE {
            cache.remove(0);
        }
        cache.push((x.buffer().clone(), y.buffer().clone(), g.clone()));
        g
    }
}

fn check_len<R: GpuReal>(what: &str, v: &GpuVec<R>, n: u64) -> ComputeResult<()> {
    if v.len() != n {
        return Err(ComputeError::Shape(format!(
            "{what}: vector of {} elements, expected {n}",
            v.len()
        )));
    }
    Ok(())
}

impl<R: GpuReal> GpuOperator<R> for H8Op<R> {
    fn dim(&self) -> u64 {
        3 * self.data().node_count()
    }

    fn apply(&self, cx: &mut ComputeCtx, x: &GpuVec<R>, y: &GpuVec<R>) -> ComputeResult<()> {
        let n = self.dim();
        check_len("H8Op::apply x", x, n)?;
        check_len("H8Op::apply y", y, n)?;
        let g = self.bind_xy(x, y);
        cx.dispatch_1d(&self.hier.apply, &[&g], self.data().node_count());
        Ok(())
    }

    fn diagonal(&self, cx: &mut ComputeCtx, out: &GpuVec<R>) -> ComputeResult<()> {
        check_len("H8Op::diagonal", out, self.dim())?;
        let g = self.bind(&self.hier.diag, &[out]);
        cx.dispatch_1d(&self.hier.diag, &[&g], self.data().node_count());
        Ok(())
    }
}

impl<R: GpuReal> GridLevelOperator<R> for H8Op<R> {
    fn nodes(&self) -> [u32; 3] {
        self.data().nodes
    }

    fn dofs_per_node(&self) -> u32 {
        3
    }

    fn fixed(&self) -> &GpuVec<u32> {
        &self.data().fixed
    }

    fn coarsen(&self, _cx: &mut ComputeCtx) -> ComputeResult<Box<dyn GridLevelOperator<R>>> {
        let next = self.level + 1;
        if next >= self.hier.levels.len() {
            return Err(ComputeError::Shape(format!(
                "H8Op::coarsen: the voxel model prepared {} levels",
                self.hier.levels.len()
            )));
        }
        Ok(Box::new(H8Op::new(
            Arc::clone(&self.gpu),
            Arc::clone(&self.hier),
            next,
        )))
    }

    fn update(&self, _cx: &mut ComputeCtx) -> ComputeResult<()> {
        // The voxel model writes every level's moduli itself (averaged in f64 on the host).
        Ok(())
    }

    fn assemble(&self, _cx: &mut ComputeCtx, ctx: &JobCtx) -> ComputeResult<SymCsr> {
        ctx.checkpoint()?;
        self.hier
            .coarse
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .take()
            .ok_or_else(|| {
                ComputeError::Shape("H8Op::assemble: no coarse matrix was prepared".to_owned())
            })
    }
}
