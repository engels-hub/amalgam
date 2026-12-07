//! S09 FRM-06 budget: C2 (2 000 faces) converts to a B-rep in < 5 s (reference machine,
//! release). `to_patches` on C2 and C1 (G1 and approximate), and with an OCCT backend
//! (`--features amg-brep/occt`) the whole `to_brep` of C2. The same packed (FRM-11), and a box
//! form of 20 000 faces for the cost of choosing the grids. Each iteration starts from a fresh
//! `SubdMesh`, so the patch table build is included.
//! Run with `cargo bench -p amg-subd --bench convert [--features amg-brep/occt]`.

#![allow(clippy::expect_used, reason = "benchmark setup")]

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;
use std::sync::Arc;

use amg_jobs::JobCtx;
use amg_subd::SubdMesh;
use amg_subd::convert::{BrepOpts, ExtraordinaryMode, to_brep, to_patches};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(c: &mut Criterion) {
    let c1 = Arc::new(common::c1());
    let c2 = Arc::new(common::c2());
    let g1 = BrepOpts::default();
    let approx = BrepOpts {
        extraordinary: ExtraordinaryMode::Approximate,
        ..BrepOpts::default()
    };
    let packed = BrepOpts {
        packed: true,
        ..BrepOpts::default()
    };
    let box20k = Arc::new(common::prim_box(58, 580.0));
    let mut grp = c.benchmark_group("convert");
    grp.sample_size(10);
    for (name, cage, o) in [
        ("c2_to_patches_g1", &c2, &g1),
        ("c2_to_patches_approximate", &c2, &approx),
        ("c1_to_patches_g1", &c1, &g1),
        ("c2_to_patches_packed", &c2, &packed),
        ("box20k_to_patches_g1", &box20k, &g1),
        ("box20k_to_patches_packed", &box20k, &packed),
    ] {
        grp.bench_function(name, |b| {
            b.iter(|| {
                let m = SubdMesh::new(Arc::clone(cage));
                to_patches(black_box(&m), o, &JobCtx::detached()).expect("converts")
            });
        });
    }
    if amg_brep::kernel_version().starts_with("occt-none") {
        eprintln!("no OCCT backend: c2_to_brep* skipped (build with --features amg-brep/occt)");
    } else {
        let k = amg_brep::OcctKernel::new(amg_brep::KernelConfig::default());
        for (name, o) in [("c2_to_brep", &g1), ("c2_to_brep_packed", &packed)] {
            grp.bench_function(name, |b| {
                b.iter(|| {
                    let m = SubdMesh::new(Arc::clone(&c2));
                    to_brep(black_box(&m), &k, o, &JobCtx::detached()).expect("converts")
                });
            });
        }
    }
    grp.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
