//! SCR-10 Done-when 4: a 1 000-line sketch built in one edit block in < 200 ms, the solve
//! excluded.
//!
//! One iteration opens a `SketchEditor` on an empty sketch of a fresh design, draws 1 000
//! non-crossing lines (each with two new end points) and commits the block as one
//! `EditFeature`. The commit's own solve time (`CommitReport::solve_ms`) is subtracted; the
//! `with_solve` variant reports the whole block. Needs no kernel:
//!
//! ```text
//! cargo bench -p amg-script --bench sketch
//! ```
#![allow(clippy::unwrap_used, clippy::expect_used, reason = "benchmark code")]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::Point2;
use amg_doc::CreatedId;
use amg_jobs::{JobSystem, JobSystemConfig};
use amg_script::host::ScriptDoc;
use amg_script::sketch::{self, PlaneInput, PointArg, SketchEditor};
use criterion::Criterion;

/// Builds the block once; returns (whole block, solve) durations.
fn block(jobs: &Arc<JobSystem>) -> (Duration, Duration) {
    let mut doc = ScriptDoc::new("bench", Arc::clone(jobs));
    let root = doc.document().design().root();
    let out = doc
        .apply(
            "Create Sketch",
            vec![sketch::new_command(PlaneInput::OriginXY, root, None)],
        )
        .unwrap();
    let id = out[0]
        .created
        .iter()
        .find_map(|c| match c {
            CreatedId::Feature(f) => Some(*f),
            _ => None,
        })
        .unwrap();
    let t0 = Instant::now();
    let mut ed = SketchEditor::open(doc.document().design(), id).unwrap();
    for i in 0..1000 {
        let y = f64::from(i) * 2.0;
        ed.line(
            PointArg::At(Point2::new(0.0, y)),
            PointArg::At(Point2::new(30.0, y + 1.0)),
            false,
        )
        .unwrap();
    }
    let rep = ed.commit(&mut doc, "1000 lines").unwrap();
    let total = t0.elapsed();
    assert!(rep.committed && rep.entities == 3000);
    (total, Duration::from_secs_f64(rep.solve_ms / 1e3))
}

fn bench(c: &mut Criterion) {
    let jobs = Arc::new(JobSystem::new(JobSystemConfig::default()).unwrap());
    let mut g = c.benchmark_group("budget/scr-sketch-1000-lines");
    g.sample_size(20);
    g.bench_function("excluding_solve", |b| {
        b.iter_custom(|iters| {
            (0..iters)
                .map(|_| {
                    let (total, solve) = block(&jobs);
                    total.saturating_sub(solve)
                })
                .sum()
        });
    });
    g.bench_function("with_solve", |b| {
        b.iter_custom(|iters| (0..iters).map(|_| block(&jobs).0).sum());
    });
    g.finish();
}

criterion::criterion_group!(benches, bench);
criterion::criterion_main!(benches);
