//! AM-05 budget (S16): arranging 100 items < 2 s (footprint hulls included). Run with
//! `cargo bench -p amg-am --bench arrange`. 100 synthetic items (boxes, 7-gon and 96-gon
//! prisms and displaced spheres of 15–70 mm, tilted at random) on the Ender-3 V3 KE bed with
//! the machine defaults. The median is printed always and asserted only under
//! `AMG_STRICT_TIMING=1`.

#![allow(
    clippy::expect_used,
    clippy::unwrap_used,
    clippy::print_stderr,
    clippy::cast_precision_loss,
    clippy::cast_possible_truncation,
    missing_docs,
    reason = "benchmark setup"
)]

use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use amg_am::arrange::{ArrangeItem, ArrangeOpts, arrange};
use amg_am::machine::{MachineKey, MachineLibrary};
use amg_am::place::Placement;
use amg_core::glam::{DQuat, DVec2, DVec3};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use criterion::{Criterion, criterion_group, criterion_main};

fn prism(n: usize, r: f64, h: f64) -> IndexedMesh {
    let mut pos = Vec::new();
    for z in [0.0, h] {
        for i in 0..n {
            let a = std::f64::consts::TAU * i as f64 / n as f64;
            pos.push(DVec3::new(r * a.cos(), r * a.sin(), z));
        }
    }
    pos.push(DVec3::ZERO);
    pos.push(DVec3::new(0.0, 0.0, h));
    let (n32, bc, tc) = (n as u32, 2 * n as u32, 2 * n as u32 + 1);
    let mut tris = Vec::new();
    for i in 0..n32 {
        let j = (i + 1) % n32;
        tris.push([i, j, n32 + j]);
        tris.push([i, n32 + j, n32 + i]);
        tris.push([bc, j, i]);
        tris.push([tc, n32 + i, n32 + j]);
    }
    IndexedMesh::new(pos, tris).expect("prism")
}

fn scaled(m: &IndexedMesh, s: DVec3) -> IndexedMesh {
    IndexedMesh::new(m.positions.iter().map(|p| *p * s).collect(), m.tris.clone()).expect("mesh")
}

fn median_ms(mut f: impl FnMut()) -> f64 {
    f();
    let mut t: Vec<f64> = (0..5)
        .map(|_| {
            let s = Instant::now();
            f();
            s.elapsed().as_secs_f64() * 1e3
        })
        .collect();
    t.sort_by(f64::total_cmp);
    t[t.len() / 2]
}

fn bench(cr: &mut Criterion) {
    let machine = MachineLibrary::builtin()
        .get(&MachineKey("builtin:creality/ender-3-v3-ke".to_owned()))
        .expect("KE")
        .clone();
    let shapes = [
        prism(4, 0.5_f64.sqrt(), 1.0),
        prism(7, 0.5, 1.0),
        prism(96, 0.5, 1.0),
        scaled(&benchmark_sphere(BenchSize::K100, 3), DVec3::splat(0.05)),
    ];
    let mut state = 0x0A05_u64;
    let mut rnd = || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        (state >> 11) as f64 / (1u64 << 53) as f64
    };
    let items: Vec<(Arc<IndexedMesh>, Placement)> = (0..100)
        .map(|k| {
            let s = DVec3::new(15.0 + 55.0 * rnd(), 15.0 + 55.0 * rnd(), 5.0 + 40.0 * rnd());
            let m = scaled(&shapes[k % shapes.len()], s);
            let tilt = DQuat::from_rotation_x(0.6 * rnd()) * DQuat::from_rotation_z(6.0 * rnd());
            (Arc::new(m), Placement::on_plate(tilt, DVec2::splat(110.0)))
        })
        .collect();
    let opts = ArrangeOpts::for_machine(&machine);
    let ctx = JobCtx::detached();
    let run = || {
        let list: Vec<ArrangeItem> = items
            .iter()
            .enumerate()
            .map(|(k, (m, p))| ArrangeItem::from_mesh(k as u64, m, p))
            .collect();
        arrange(&list, &machine.volume, &[], &opts, &ctx).expect("arrange")
    };
    let r = run();
    let ms = median_ms(|| {
        black_box(run());
    });
    let tris: usize = items.iter().map(|(m, _)| m.face_count()).sum();
    eprintln!(
        "AM-05 100 items ({tris} tris): arrange {ms:.1} ms (budget 2000), {} plates, utilisation {:.3}",
        r.plates, r.utilisation
    );
    if std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1") {
        assert!(ms < 2000.0, "arrange 100 items {ms:.1} ms");
    }
    let mut g = cr.benchmark_group("arrange");
    g.sample_size(10);
    g.bench_function("100_items_ke", |b| b.iter(|| black_box(run())));
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
