//! Shared helpers for the `amg-implicit` tests and benches.

#![allow(dead_code, clippy::expect_used, reason = "shared test helpers")]

pub mod connect_cases;
pub mod csg;
#[cfg(feature = "fidget-bench")]
pub mod fidget_tree;

use std::sync::Arc;

use amg_core::{Aabb3, Point3, Vec3};
use amg_implicit::{SampleRequest, SdfGraph};
use amg_jobs::JobCtx;
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::{BvhOpts, FaceId, IndexedMesh, MeshSpatial};

/// Small deterministic generator (SplitMix64).
#[derive(Clone, Debug)]
pub struct Rng(pub u64);

impl Rng {
    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    pub fn f(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.f()
    }
    pub fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    pub fn in_box(&mut self, b: &Aabb3) -> Point3 {
        Point3::new(
            self.range(b.min.x, b.max.x),
            self.range(b.min.y, b.max.y),
            self.range(b.min.z, b.max.z),
        )
    }
}

pub fn spatial(m: IndexedMesh) -> Arc<MeshSpatial> {
    Arc::new(
        MeshSpatial::build(Arc::new(m), &BvhOpts::default(), &JobCtx::detached()).expect("bvh"),
    )
}

/// A point on a random face, moved along the face normal by a uniform offset in
/// `[-max_off, max_off]`. Faces are picked uniformly by index.
pub fn near_surface(m: &IndexedMesh, rng: &mut Rng, max_off: f64) -> Point3 {
    loop {
        let f = rng.below(m.face_count()) as u32;
        let [a, b, c] = m.triangle(FaceId(f));
        let n = (b - a).cross(c - a);
        let len = n.length();
        if len.is_nan() || len <= 0.0 {
            continue;
        }
        let (mut u, mut v) = (rng.f(), rng.f());
        if u + v > 1.0 {
            (u, v) = (1.0 - u, 1.0 - v);
        }
        let q = a + (b - a) * u + (c - a) * v;
        return q + n / len * rng.range(-max_off, max_off);
    }
}

/// The 1 M-triangle budget mesh: the S07 displaced benchmark sphere (1 003 520 triangles)
/// scaled by 5 to a ~100 mm part (radius 50 mm, 6 % relief).
pub fn budget_mesh() -> IndexedMesh {
    let mut m = benchmark_sphere(BenchSize::M1, 1);
    for p in &mut m.positions {
        *p *= 5.0;
    }
    m
}

/// `n` deterministic query points within `band` of the surface of `m`.
pub fn band_points(m: &IndexedMesh, n: usize, band: f64, seed: u64) -> Vec<Point3> {
    let mut rng = Rng(seed);
    (0..n).map(|_| near_surface(m, &mut rng, band)).collect()
}

/// `n` deterministic query points uniform in the mesh bounding box grown by `pad`.
pub fn box_points(m: &IndexedMesh, n: usize, pad: f64, seed: u64) -> Vec<Point3> {
    let b = m.aabb();
    let b = Aabb3::new(b.min - Point3::splat(pad), b.max + Point3::splat(pad));
    let mut rng = Rng(seed);
    (0..n).map(|_| rng.in_box(&b)).collect()
}

/// Mean edge length of `m`.
pub fn mean_edge(m: &IndexedMesh) -> f64 {
    let mut sum = 0.0;
    for t in &m.tris {
        for k in 0..3 {
            sum += (m.positions[t[k] as usize] - m.positions[t[(k + 1) % 3] as usize]).length();
        }
    }
    sum / (3.0 * m.face_count().max(1) as f64)
}

/// The IMP-02 request for `g` at `res` cells along the longest side of its bounds (grown by
/// 2 %), band 2 cells: "R1 at 512³ effective resolution" is `r1_request(&r1(1), 512)`.
pub fn r1_request(g: &SdfGraph, res: u32) -> SampleRequest {
    let b = g.bounds();
    let pad = b.size().max_element() * 0.01;
    let bounds = Aabb3::new(b.min - Vec3::splat(pad), b.max + Vec3::splat(pad));
    let h = bounds.size().max_element() / f64::from(res);
    SampleRequest {
        bounds,
        cell_size: h,
        band: 2.0 * h,
    }
}

/// R2 "lattice-bracket" (S08 Performance targets), scaled by `s` (1 = the reference case):
/// rounded box 100 × 60 × 40 mm (corner radius 5 mm) centred at the origin, gyroid sheet with
/// an 8 mm cell and a 0.8 mm wall, 1.5 mm skin. Cell, wall and skin are not scaled.
pub fn r2_lattice_bracket(s: f64) -> SdfGraph {
    use amg_implicit::{
        GraphBuilder, LatticeNode, Node, Primitive, Scalar, Skin, TpmsKind, TpmsMode,
    };
    let mut b = GraphBuilder::new();
    let body = b
        .add(Node::Prim(Primitive::Box {
            half: Vec3::new(50.0, 30.0, 20.0) * s,
            corner_r: 5.0 * s.min(1.0),
        }))
        .expect("box");
    let lat = b
        .add(Node::Lattice(LatticeNode::tpms(
            TpmsKind::Gyroid,
            TpmsMode::Sheet,
            8.0,
            Scalar::Const(0.8),
        )))
        .expect("gyroid");
    let root = b
        .add(Node::InBody {
            lattice: lat,
            body,
            skin: Some(Skin {
                thickness: Scalar::Const(1.5),
                open_groups: Vec::new(),
            }),
            solid_regions: Vec::new(),
        })
        .expect("in body");
    b.finish(root).expect("bounded")
}

/// IMP-05: the camera of frame `i` of an orbit around the R2 box (iso elevation, fitted to a
/// `size` view with a 0.6 rad vertical field of view).
pub fn r2_orbit_camera(
    i: usize,
    frames: usize,
    size: [u32; 2],
) -> amg_implicit::preview::CameraUniform {
    let a = std::f64::consts::TAU * i as f64 / frames.max(1) as f64 + 0.6;
    let dist = 190.0;
    let eye = Point3::new(dist * a.cos() * 0.82, dist * a.sin() * 0.82, dist * 0.57);
    amg_implicit::preview::CameraUniform::perspective(eye, Point3::ZERO, Vec3::Z, 0.6, size, 0.2)
}

/// IMP-05: GPU milliseconds of the ray march of `vols` for each frame of an R2 orbit, from
/// timestamp queries around the passes (the device needs `TIMESTAMP_QUERY`).
pub fn time_raymarch(
    gpu: &Arc<amg_jobs::gpu::Gpu>,
    m: &amg_implicit::RayMarcher,
    vols: &[&amg_implicit::PreviewVolume],
    size: [u32; 2],
    frames: usize,
) -> Vec<f64> {
    use amg_implicit::preview::{MarchOptions, PreviewTargets};
    use amg_jobs::gpu::wgpu;
    let t = PreviewTargets::new(gpu, size);
    let set = gpu.device().create_query_set(&wgpu::QuerySetDescriptor {
        label: Some("raymarch timing"),
        ty: wgpu::QueryType::Timestamp,
        count: 2,
    });
    let resolve = gpu.device().create_buffer(&wgpu::BufferDescriptor {
        label: Some("raymarch timing resolve"),
        size: 16,
        usage: wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    });
    let period = f64::from(gpu.queue().get_timestamp_period());
    // One warm-up frame (first use of the pipelines and buffers).
    let mut out = Vec::with_capacity(frames);
    for i in 0..=frames {
        let cam = r2_orbit_camera(i, frames, size);
        let mut enc = gpu
            .device()
            .create_command_encoder(&wgpu::CommandEncoderDescriptor::default());
        m.encode_with(
            &mut enc,
            &cam,
            vols,
            &t.color_view,
            &t.depth_view,
            size,
            &MarchOptions {
                lighting: amg_implicit::preview::PreviewLighting::Studio,
                timestamps: Some((&set, 0)),
            },
        );
        enc.resolve_query_set(&set, 0..2, &resolve, 0);
        gpu.queue().submit([enc.finish()]);
        let ticks = gpu
            .readback::<u64>(&resolve, 0..16)
            .wait()
            .expect("timestamps");
        if i > 0 {
            out.push(ticks[1].wrapping_sub(ticks[0]) as f64 * period * 1e-6);
        }
    }
    out
}
