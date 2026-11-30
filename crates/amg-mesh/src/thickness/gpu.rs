//! The GPU path of the wall thickness: `thickness.wgsl` over the MESH-03 BVH on the shared
//! FND-09 device. Vertices go in batches (one dispatch and one readback each), so the job can
//! report progress and stop between them.

use amg_core::Point3;
use amg_jobs::JobCtx;
use amg_jobs::gpu::{ComputePipelineDesc, Gpu, wgpu};

use super::Prep;
use crate::error::{MeshError, MeshResult};
use crate::spatial::MeshSpatial;

const WGSL: &str = include_str!("thickness.wgsl");
/// Traversal stack of the kernel (`STACK`); deeper trees go to the CPU.
const STACK: usize = 64;
/// Kernel workgroup size.
const WG: u32 = 64;
/// Vertices per dispatch.
const BATCH: u32 = 1 << 16;

#[repr(C)]
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
struct GpuNode {
    mn: [f32; 3],
    a: u32,
    mx: [f32; 3],
    count: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
struct Params {
    first: u32,
    count: u32,
    rays: u32,
    _pad0: u32,
    orient: f32,
    t_min: f32,
    t_max: f32,
    cos_a: f32,
    sin_a: f32,
    _pad1: [f32; 3],
}

fn gpu_err(e: impl std::fmt::Display) -> MeshError {
    MeshError::Gpu(e.to_string())
}

/// Whether the mesh fits the device: buffer sizes within its storage-binding limit, the BVH
/// shallow enough for the kernel's stack, and a non-empty mesh.
pub(super) fn check(gpu: &Gpu, s: &MeshSpatial) -> MeshResult<()> {
    if gpu.is_lost() {
        return Err(MeshError::Gpu("the GPU device was lost".into()));
    }
    let m = s.mesh();
    let limit = gpu.device().limits().max_storage_buffer_binding_size;
    let largest = [
        s.bvh().node_count() as u64 * 32,
        m.tris.len() as u64 * 12,
        m.positions.len() as u64 * 16,
    ]
    .into_iter()
    .max()
    .unwrap_or(0);
    if largest > limit {
        return Err(MeshError::Gpu(format!(
            "a {largest}-byte buffer exceeds the device's storage limit of {limit} bytes"
        )));
    }
    if s.bvh().depth() + 1 > STACK {
        return Err(MeshError::Gpu(format!(
            "BVH depth {} exceeds the kernel stack of {STACK}",
            s.bvh().depth()
        )));
    }
    if m.tris.is_empty() || m.positions.is_empty() {
        return Err(MeshError::Gpu("empty mesh".into()));
    }
    u32::try_from(m.positions.len()).map_err(|_| MeshError::TooLarge {
        count: m.positions.len(),
    })?;
    Ok(())
}

/// Largest f32 `<= v`.
fn down(v: f64) -> f32 {
    let f = v as f32;
    if f64::from(f) > v { f.next_down() } else { f }
}

/// Smallest f32 `>= v`.
fn up(v: f64) -> f32 {
    let f = v as f32;
    if f64::from(f) < v { f.next_up() } else { f }
}

pub(super) fn run(gpu: &Gpu, s: &MeshSpatial, prep: &Prep, ctx: &JobCtx) -> MeshResult<Vec<f64>> {
    let m = s.mesh();
    let bounds = m.aabb();
    let c = if bounds.is_empty() {
        Point3::ZERO
    } else {
        bounds.center()
    };
    // Node bounds rebased to `c`, rounded outward so f32 never loses a hit.
    let bvh = s.bvh();
    let nodes: Vec<GpuNode> = bvh
        .nodes
        .iter()
        .map(|n| {
            let lo = n.min64() - c;
            let hi = n.max64() - c;
            GpuNode {
                mn: [down(lo.x), down(lo.y), down(lo.z)],
                a: n.left_or_first,
                mx: [up(hi.x), up(hi.y), up(hi.z)],
                count: n.count,
            }
        })
        .collect();
    let verts: Vec<[f32; 4]> = m
        .positions
        .iter()
        .map(|p| {
            let q = (*p - c).as_vec3();
            [q.x, q.y, q.z, 0.0]
        })
        .collect();
    let normals: Vec<[f32; 4]> = prep
        .normals
        .iter()
        .map(|n| {
            let q = n.as_vec3();
            [q.x, q.y, q.z, 0.0]
        })
        .collect();
    let tris: &[u32] = m.tris.as_flattened();
    ctx.checkpoint()?;

    let pipeline = gpu
        .compute_pipeline(&ComputePipelineDesc::new(
            "mesh wall thickness",
            WGSL,
            "main",
        ))
        .map_err(gpu_err)?;
    let storage = wgpu::BufferUsages::STORAGE;
    let b_nodes = gpu.upload("thickness nodes", &nodes, storage);
    let b_prims = gpu.upload("thickness prims", &bvh.prim_indices, storage);
    let b_verts = gpu.upload("thickness verts", &verts, storage);
    let b_tris = gpu.upload("thickness tris", tris, storage);
    let b_normals = gpu.upload("thickness normals", &normals, storage);
    drop((nodes, verts, normals));
    let n = u32::try_from(m.positions.len()).map_err(|_| MeshError::TooLarge {
        count: m.positions.len(),
    })?;
    let batch = BATCH.min(n);
    let b_out = gpu.storage::<f32>(
        "thickness out",
        u64::from(batch),
        wgpu::BufferUsages::COPY_SRC,
    );
    let layout = pipeline.get_bind_group_layout(0);
    let mut out = Vec::with_capacity(n as usize);
    let mut first = 0u32;
    while first < n {
        ctx.checkpoint()?;
        let count = batch.min(n - first);
        let params = Params {
            first,
            count,
            rays: prep.rays,
            _pad0: 0,
            orient: prep.orient as f32,
            t_min: prep.t_min as f32,
            t_max: prep.t_max as f32,
            cos_a: prep.cos_a as f32,
            sin_a: prep.sin_a as f32,
            _pad1: [0.0; 3],
        };
        let b_params = gpu.upload(
            "thickness params",
            std::slice::from_ref(&params),
            wgpu::BufferUsages::UNIFORM,
        );
        let entries: Vec<wgpu::BindGroupEntry<'_>> = [
            &b_nodes, &b_prims, &b_verts, &b_tris, &b_normals, &b_out, &b_params,
        ]
        .into_iter()
        .zip(0u32..)
        .map(|(b, binding)| wgpu::BindGroupEntry {
            binding,
            resource: b.as_entire_binding(),
        })
        .collect();
        let bind = gpu.device().create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("thickness"),
            layout: &layout,
            entries: &entries,
        });
        let mut enc = gpu
            .device()
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("thickness"),
            });
        {
            let mut pass = enc.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("thickness"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&pipeline);
            pass.set_bind_group(0, &bind, &[]);
            pass.dispatch_workgroups(count.div_ceil(WG), 1, 1);
        }
        gpu.queue().submit([enc.finish()]);
        let got: Vec<f32> = gpu
            .readback(&b_out, 0..u64::from(count) * 4)
            .wait()
            .map_err(gpu_err)?;
        out.extend(got.into_iter().map(|t| {
            if t >= 0.0 {
                f64::from(t)
            } else {
                f64::INFINITY
            }
        }));
        first += count;
        ctx.progress(first as f32 / n as f32);
    }
    Ok(out)
}
