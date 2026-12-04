//! AM-04 budget (S16): `optimize_orientation` < 2 s at 100 k triangles and < 20 s at 1 M (CPU,
//! Min supports on the Ender-3 V3 KE, the mesh index built beforehand). Also times the Resin
//! preset (AM-15 terms) at 100 k for the record. Run with `cargo bench -p amg-am --bench orient`.
//! The medians are printed always and asserted only under `AMG_STRICT_TIMING=1`.

#![allow(
    clippy::expect_used,
    clippy::print_stderr,
    missing_docs,
    reason = "benchmark setup"
)]

use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use amg_am::machine::{MachineKey, MachineLibrary};
use amg_am::orient::{OrientOpts, OrientPreset, optimize_orientation};
use amg_am::overhang::AnalysisSettings;
use amg_jobs::JobCtx;
use amg_mesh::corpus::bench::{BenchSize, benchmark_sphere};
use amg_mesh::{BvhOpts, MeshSpatial};
use criterion::{Criterion, criterion_group, criterion_main};

fn median_s(runs: usize, mut f: impl FnMut()) -> f64 {
    let mut t: Vec<f64> = (0..runs)
        .map(|_| {
            let s = Instant::now();
            f();
            s.elapsed().as_secs_f64()
        })
        .collect();
    t.sort_by(f64::total_cmp);
    t[t.len() / 2]
}

fn opts(machine: &str, preset: OrientPreset) -> OrientOpts {
    let m = MachineLibrary::builtin()
        .get(&MachineKey(machine.into()))
        .expect("machine")
        .clone();
    OrientOpts::for_machine(&m, &AnalysisSettings::for_machine(&m), preset)
}

fn bench(cr: &mut Criterion) {
    let ctx = JobCtx::detached();
    let fff = opts(
        "builtin:creality/ender-3-v3-ke-kcm",
        OrientPreset::MinSupport,
    );
    let resin = opts("builtin:elegoo/mars-3-pro", OrientPreset::Resin);
    let strict = std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1");
    let mut spatials = Vec::new();
    for (size, budget, runs) in [(BenchSize::K100, 2.0, 5), (BenchSize::M1, 20.0, 3)] {
        let mesh = Arc::new(benchmark_sphere(size, 7));
        let tris = mesh.face_count();
        let t0 = Instant::now();
        let s = MeshSpatial::build(mesh, &BvhOpts::default(), &ctx).expect("index");
        let index_s = t0.elapsed().as_secs_f64();
        let fff_s = median_s(runs, || {
            black_box(optimize_orientation(&s, &fff, None, &ctx).expect("optimise"));
        });
        eprintln!(
            "AM-04 {tris} tris: optimize_orientation Min supports (FFF) median {fff_s:.3} s of {runs} (budget {budget} s), index {index_s:.3} s"
        );
        if size == BenchSize::K100 {
            let resin_s = median_s(3, || {
                black_box(optimize_orientation(&s, &resin, None, &ctx).expect("optimise"));
            });
            eprintln!(
                "AM-04 {tris} tris: optimize_orientation Resin (Mars 3 Pro) median {resin_s:.3} s of 3"
            );
        }
        if strict {
            assert!(fff_s < budget, "{tris} tris: {fff_s:.3} s ≥ {budget} s");
        }
        spatials.push((tris, s));
    }

    let mut g = cr.benchmark_group("orient");
    g.sample_size(10);
    let (tris, s) = &spatials[0];
    g.bench_function(format!("optimize_min_support_{tris}"), |b| {
        b.iter(|| black_box(optimize_orientation(s, &fff, None, &ctx).expect("optimise")));
    });
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
