//! INS-04 budget (S05 Done-when): interference of 50 bodies × 100 k triangles < 2 s.
//!
//! The scene: 50 geodesic spheres (k = 71: 100 820 triangles each, every body its own mesh)
//! of radius 10 on a 5 × 10 grid, so the broad phase sees 1 225 pairs.
//! - `assembly`: 19.6 mm apart along x (neighbours in a row overlap by 0.4 mm: 45 interfering
//!   pairs, each with its Manifold volume), 20.4 mm along y (rows 0.4 mm apart, their boxes
//!   don't meet: the broad phase drops those pairs).
//! - `dense`: 19.6 mm along both axes: 85 interfering pairs, each with its Manifold volume
//!   (the worst case of this grid).
//!
//! BVHs are cached after the first run (S05 §Performance: "BVHs already built unless
//! stated"); the first, cold call is printed too. Run with
//! `cargo bench -p amg-features --features manifold --bench inspect_interference`.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    missing_docs,
    reason = "bench code"
)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Transform, Vec3};
use amg_features::inspect::interfere::{InterferenceBody, InterferenceOpts, interference_report};
use amg_jobs::JobCtx;
use amg_mesh::MeshBody;
use amg_mesh::corpus::bench::geodesic_sphere;
use criterion::{Criterion, criterion_group, criterion_main};

fn scene(dx: f64, dy: f64) -> Vec<InterferenceBody> {
    let sphere = geodesic_sphere(71, 10.0, None);
    (0..50)
        .map(|i| {
            let (row, col) = (i / 10, i % 10);
            let body = MeshBody::from_arc(Arc::new(sphere.clone()));
            let t = Transform::from_translation(Vec3::new(
                f64::from(col) * dx,
                f64::from(row) * dy,
                0.0,
            ));
            InterferenceBody::Mesh(body, t)
        })
        .collect()
}

fn bench(cr: &mut Criterion) {
    let ctx = JobCtx::detached();
    let opts = InterferenceOpts {
        include_coincident: true,
        ..InterferenceOpts::default()
    };
    let mut g = cr.benchmark_group("inspect_interference");
    g.sample_size(10);
    g.measurement_time(Duration::from_secs(20));
    for (name, dx, dy) in [("assembly", 19.6, 20.4), ("dense", 19.6, 19.6)] {
        let bodies = scene(dx, dy);
        let t0 = Instant::now();
        let r = interference_report(&bodies, &opts, &ctx).expect("interference");
        let interfering = r
            .pairs
            .iter()
            .filter(|p| p.contact.is_interfering())
            .count();
        eprintln!(
            "{name}: first (cold, BVH build) {:?}; {} candidates of {}, {interfering} \
             interfering, {} touching, {} failed, first volume {:?}",
            t0.elapsed(),
            r.candidates,
            r.total_pairs,
            r.pairs.len() - interfering,
            r.failed.len(),
            r.pairs.first().and_then(|p| p.contact.volume()),
        );
        let t1 = Instant::now();
        interference_report(&bodies, &opts, &ctx).expect("interference");
        eprintln!("{name}: second (BVHs cached) {:?}", t1.elapsed());
        let no_volume = InterferenceOpts {
            compute_volume: false,
            ..opts
        };
        let t2 = Instant::now();
        interference_report(&bodies, &no_volume, &ctx).expect("interference");
        eprintln!("{name}: without volumes {:?}", t2.elapsed());
        g.bench_function(format!("50x100k_{name}"), |b| {
            b.iter(|| interference_report(&bodies, &opts, &ctx).expect("interference"));
        });
    }
    g.finish();
}

criterion_group!(benches, bench);
criterion_main!(benches);
