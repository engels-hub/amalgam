//! ASM-04 budgets (S06 note §9, assembly-stage rows):
//! - assembly stage, 50 occurrences, 60 joints incl. one closed loop: < 5 ms median
//!   (`asm04/stage_50_satisfied`: seeds already solved, the usual recompute;
//!   `asm04/stage_50_perturbed`: one part per mechanism moved, the solver iterates);
//! - assembly stage, 500 occurrences, mostly grounded/rigid: < 20 ms median;
//! - assembly stage with an unchanged key: < 0.2 ms;
//! - drag frame, 4-bar or 50-occurrence mechanism: p95 < 2 ms.
//!
//! Timing assertions only under `AMG_STRICT_TIMING=1`; the measured medians / p95 are printed.

#![allow(
    clippy::unwrap_used,
    clippy::print_stdout,
    missing_docs,
    reason = "benchmark harness"
)]

#[path = "../tests/asm_fixtures/mod.rs"]
mod fixtures;

use std::hint::black_box;
use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Point3, Transform};
use amg_doc::joints::{AsmDrag, AsmItem, DragTarget, assembly_stage, items_in_order};
use amg_doc::{Command, ComponentId, Design, Document, FeatureId, GeomCache, OccurrenceId};
use criterion::{Criterion, criterion_group, criterion_main};
use fixtures::{CRANK, four_bar, jobs, planar};

fn strict() -> bool {
    std::env::var("AMG_STRICT_TIMING").is_ok_and(|v| v == "1")
}

fn evaluated(doc: &mut Document) -> (Design, Vec<(FeatureId, ComponentId, AsmItem)>) {
    doc.recompute_blocking(&jobs()).unwrap();
    let design = doc.design().clone();
    let items = items_in_order(&design, doc.evaluated());
    (design, items)
}

/// One part of every 4 gets a pending move (the solver has to iterate).
fn perturbed(mut doc: Document, occs: &[OccurrenceId]) -> Document {
    let moves: Vec<(OccurrenceId, Transform)> = occs
        .iter()
        .step_by(4)
        .filter(|o| !doc.design().occurrence(**o).unwrap().grounded)
        .map(|o| {
            (
                *o,
                doc.design().seed_transform(*o).unwrap() * planar(0.7, -0.4, 0.05),
            )
        })
        .collect();
    doc.apply(Command::SetPendingPositions {
        moves,
        joint_states: Vec::new(),
    })
    .unwrap();
    doc
}

fn median_of(mut f: impl FnMut() -> Duration, n: usize) -> Duration {
    let mut t: Vec<Duration> = (0..n).map(|_| f()).collect();
    t.sort();
    t[n / 2]
}

fn p95(mut t: Vec<Duration>) -> Duration {
    t.sort();
    t[(t.len() * 95).div_ceil(100) - 1]
}

/// A fresh cache per call: no reuse, the full solve.
fn stage_fresh(d: &Design, items: &[(FeatureId, ComponentId, AsmItem)]) -> Duration {
    let cache = GeomCache::new(1 << 20);
    let t0 = Instant::now();
    black_box(assembly_stage(d, items, &cache));
    t0.elapsed()
}

fn bench(c: &mut Criterion) {
    let mut report = Vec::new();

    // ---- 50 occurrences, 60 joints ----
    let (mut doc50, occs50, feats50) = fixtures::assembly_50();
    assert_eq!((occs50.len(), feats50.len()), (50, 60));
    let (d50, items50) = evaluated(&mut doc50);
    let first = assembly_stage(&d50, &items50, &GeomCache::new(1 << 20));
    assert!(
        first
            .solution
            .diagnostics
            .iter()
            .all(|d| !d.issue.is_warning()),
        "{:?}",
        first.solution.diagnostics
    );
    c.bench_function("asm04/stage_50_satisfied", |b| {
        b.iter(|| stage_fresh(black_box(&d50), black_box(&items50)));
    });
    let m = median_of(|| stage_fresh(&d50, &items50), 51);
    report.push(format!(
        "stage 50 occ / 60 joints, satisfied seeds: median {m:?} (budget 5 ms)"
    ));
    let ok_50a = m < Duration::from_millis(5);

    let mut doc50p = perturbed(doc50, &occs50);
    let (d50p, items50p) = evaluated(&mut doc50p);
    let st = assembly_stage(&d50p, &items50p, &GeomCache::new(1 << 20));
    assert!(st.solution.stats.iterations > 0);
    c.bench_function("asm04/stage_50_perturbed", |b| {
        b.iter(|| stage_fresh(black_box(&d50p), black_box(&items50p)));
    });
    let m = median_of(|| stage_fresh(&d50p, &items50p), 51);
    report.push(format!(
        "stage 50 occ / 60 joints, perturbed seeds ({} iterations, {} systems): median {m:?} (budget 5 ms)",
        st.solution.stats.iterations, st.solution.stats.systems
    ));
    let ok_50b = m < Duration::from_millis(5);

    // ---- unchanged key ----
    let cache = GeomCache::new(1 << 20);
    assembly_stage(&d50p, &items50p, &cache);
    c.bench_function("asm04/stage_50_unchanged_key", |b| {
        b.iter(|| {
            black_box(assembly_stage(
                black_box(&d50p),
                black_box(&items50p),
                &cache,
            ))
        });
    });
    let m = median_of(
        || {
            let t0 = Instant::now();
            let out = assembly_stage(&d50p, &items50p, &cache);
            assert!(out.reused);
            t0.elapsed()
        },
        101,
    );
    report.push(format!(
        "stage 50, unchanged key: median {m:?} (budget 0.2 ms)"
    ));
    let ok_key = m < Duration::from_micros(200);

    // ---- 500 occurrences, mostly grounded / rigid ----
    let (doc500, occs500, feats500) = fixtures::assembly_500();
    assert_eq!(occs500.len(), 500);
    let mut doc500 = perturbed(doc500, &occs500);
    let (d500, items500) = evaluated(&mut doc500);
    let st = assembly_stage(&d500, &items500, &GeomCache::new(1 << 20));
    c.bench_function("asm04/stage_500_rigid", |b| {
        b.iter(|| stage_fresh(black_box(&d500), black_box(&items500)));
    });
    let m = median_of(|| stage_fresh(&d500, &items500), 21);
    report.push(format!(
        "stage 500 occ ({} joints, {} clusters, {} systems): median {m:?} (budget 20 ms)",
        feats500.len(),
        st.solution.stats.clusters,
        st.solution.stats.systems
    ));
    let ok_500 = m < Duration::from_millis(20);

    // ---- drag frames ----
    let mut fb = four_bar(0.0, 1.0);
    fb.doc.recompute_blocking(&jobs()).unwrap();
    let eval = Arc::clone(fb.doc.evaluated());
    let mut drag = AsmDrag::start(
        fb.doc.design(),
        &eval,
        &[fb.occ[0]],
        Point3::new(CRANK, 0.0, 0.0),
    )
    .unwrap();
    let mut step = 0u32;
    c.bench_function("asm04/drag_frame_four_bar", |b| {
        b.iter(|| {
            step += 1;
            let th = f64::from(step % 360).to_radians();
            black_box(drag.update(DragTarget::Pose(Transform::from_rotation_z(th))))
        });
    });
    let times: Vec<Duration> = (1..=720)
        .map(|k| {
            let th = f64::from(k).to_radians() * 0.5;
            let t0 = Instant::now();
            black_box(drag.update(DragTarget::Pose(Transform::from_rotation_z(th))));
            t0.elapsed()
        })
        .collect();
    let p = p95(times);
    report.push(format!("drag frame 4-bar: p95 {p:?} (budget 2 ms)"));
    let ok_drag4 = p < Duration::from_millis(2);

    // A 50-occurrence assembly: drag the 4-bar's coupler by a point.
    let eval = Arc::clone(doc50p.evaluated());
    let grab = eval
        .world_transform(&[occs50[1]])
        .unwrap()
        .transform_point3(Point3::ZERO);
    let mut drag = AsmDrag::start(doc50p.design(), &eval, &[occs50[1]], grab).unwrap();
    let times: Vec<Duration> = (1..=400)
        .map(|k| {
            let a = f64::from(k) * 0.01;
            let target = grab + Point3::new(3.0 * a.sin(), 3.0 * (1.0 - a.cos()), 0.0);
            let t0 = Instant::now();
            black_box(drag.update(DragTarget::Point(target)));
            t0.elapsed()
        })
        .collect();
    let p = p95(times);
    report.push(format!(
        "drag frame in the 50-occurrence assembly: p95 {p:?} (budget 2 ms)"
    ));
    let ok_drag50 = p < Duration::from_millis(2);

    for line in &report {
        println!("ASM-04 budget: {line}");
    }
    if strict() {
        assert!(
            ok_50a && ok_50b && ok_key && ok_500 && ok_drag4 && ok_drag50,
            "{report:#?}"
        );
    }
}

criterion_group!(benches, bench);
criterion_main!(benches);
