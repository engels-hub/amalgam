//! MESH-31 budget (S07): edge extraction on a 1 M-triangle mesh takes < 200 ms.
//! Run with `cargo bench -p amg-mesh --bench mesh_edges`.

#![allow(clippy::expect_used, clippy::print_stderr)] // benchmark setup panics on bad fixtures

#[path = "../tests/segment_common/mod.rs"]
mod parts;

use amg_jobs::JobCtx;
use amg_mesh::{EdgeExtractOpts, SegmentOpts, extract_edges, segment_face_groups};
use criterion::{Criterion, criterion_group, criterion_main};

fn bench(cr: &mut Criterion) {
    let ctx = JobCtx::detached();
    let mut segmented = parts::l_bracket_fine(15, false);
    segment_face_groups(&mut segmented.mesh, &SegmentOpts::default(), &ctx).expect("segment");
    let cases = [
        ("l_bracket_1.1M", parts::l_bracket_fine(15, false)),
        ("l_bracket_1.1M_noise", parts::l_bracket_fine(15, true)),
        ("l_bracket_1.1M_segmented", segmented),
        ("shaft_1.1M", parts::shaft_fine(1200, 0.1, false)),
    ];
    let mut g = cr.benchmark_group("mesh_edges");
    g.sample_size(10);
    for (name, p) in cases {
        let opts = EdgeExtractOpts::default();
        let found = extract_edges(&p.mesh, &opts, &ctx).expect("edges");
        eprintln!(
            "{name}: {} faces, {} edges",
            p.mesh.face_count(),
            found.len()
        );
        g.bench_function(name, |b| {
            b.iter(|| extract_edges(&p.mesh, &opts, &ctx).expect("edges"));
        });
    }
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
