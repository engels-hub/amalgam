//! AM-15 budget (S16): the resin check of a 1 M-triangle model at 0.05 mm layers runs in < 15 s
//! as a job. Inputs: the MESH-28 benchmark sphere (≈ 21 mm tall, ≈ 400 layers), the same mesh
//! scaled ×5 (≈ 106 mm, ≈ 2 000 layers) and a hollowed sphere (outer shell + inward copy at 0.8:
//! a cavity, a suction cup and a drain suggestion; 2 M triangles). The MESH-03 index is built
//! once, as the UI caches it. Run with `cargo bench -p amg-am --bench resin`; medians are printed
//! always and asserted only under `AMG_STRICT_TIMING=1`.

#![allow(
    clippy::expect_used,
    clippy::print_stderr,
    clippy::print_stdout,
    missing_docs,
    reason = "benchmark setup"
)]

use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use amg_am::machine::{MachineKey, MachineLibrary};
use amg_am::place::{Placement, ZMode, effective_transform};
use amg_am::resin::{ResinOpts, check_resin};
use amg_core::glam::{DQuat, DVec2};
use amg_jobs::JobCtx;
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};
use criterion::{Criterion, criterion_group, criterion_main};

fn median_s(mut f: impl FnMut()) -> f64 {
    f();
    let mut t: Vec<f64> = (0..5)
        .map(|_| {
            let s = Instant::now();
            f();
            s.elapsed().as_secs_f64()
        })
        .collect();
    t.sort_by(f64::total_cmp);
    t[t.len() / 2]
}

fn hollow(m: &IndexedMesh) -> IndexedMesh {
    let b = m.aabb();
    let c = (b.min + b.max) * 0.5;
    let mut pos = m.positions.clone();
    let n = pos.len() as u32;
    pos.extend(m.positions.iter().map(|p| c + (*p - c) * 0.8));
    let mut tris = m.tris.clone();
    tris.extend(m.tris.iter().map(|t| [t[0] + n, t[2] + n, t[1] + n]));
    IndexedMesh::new(pos, tris).expect("hollow")
}

fn bench(cr: &mut Criterion) {
    let ctx = JobCtx::detached();
    let machine = MachineLibrary::builtin()
        .get(&MachineKey("builtin:elegoo/mars-3-pro".to_owned()))
        .cloned()
        .expect("Mars 3 Pro");
    let o = ResinOpts::for_machine(&machine);
    let mut g = cr.benchmark_group("resin_1M");
    g.sample_size(10);
    let sphere = benchmark_sphere(BenchSize::M1, 7);
    let mut tall = sphere.clone();
    for p in &mut tall.positions {
        *p *= 5.0;
    }
    let hollowed = hollow(&sphere);
    for (name, m) in [
        ("sphere", sphere),
        ("sphere_x5", tall),
        ("hollow", hollowed),
    ] {
        let mesh = Arc::new(m);
        let s = MeshSpatial::build(mesh.clone(), &BvhOpts::default(), &ctx).expect("bvh");
        let p = Placement {
            rotation: DQuat::from_rotation_z(0.4),
            xy: DVec2::new(70.0, 45.0),
            z: ZMode::OnPlate { elevation: 5.0 },
        };
        let t = effective_transform(&mesh, &p);
        let first = check_resin(&s, &t, &o, &ctx).expect("check");
        let full = median_s(|| {
            black_box(check_resin(&s, &t, &o, &ctx).expect("check"));
        });
        eprintln!(
            "AM-15 {name}: {} tris, {} layers, cell {:.3} mm: {full:.3} s (budget 15)",
            mesh.face_count(),
            first.layers.len(),
            first.grid.cell
        );
        if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
            assert!(full < 15.0, "{name}: {full:.3} s");
        }
        g.bench_function(name, |b| {
            b.iter(|| black_box(check_resin(&s, &t, &o, &ctx).expect("check")));
        });
    }
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
