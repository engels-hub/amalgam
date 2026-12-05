//! SCR-09 Done-when 5 (S18 Performance targets): a selector on a 10 k-face body < 20 ms.
//!
//! The body is a 400 × 400 × 10 mm plate with 100 × 100 round holes of two radii (10 006 faces,
//! `tests/common/plate.rs`). Each selector runs **cold** (a new `SelectCache`, as the first
//! selector after an edit) and **warm** (the cache of an earlier selector at the same
//! revision, as the later steps of a chain and later selectors of a script). Needs the `occt`
//! feature:
//!
//! ```text
//! cargo bench -p amg-script --features occt --bench select
//! ```
#![allow(clippy::unwrap_used, clippy::expect_used, reason = "benchmark code")]

#[cfg(feature = "occt")]
#[path = "../tests/common/plate.rs"]
mod plate;

#[cfg(feature = "occt")]
mod run {
    use std::hint::black_box;
    use std::sync::Arc;

    use amg_core::{Point3, Vec3};
    use amg_doc::{GeomClass, TopoKind};
    use amg_script::select::{self, Filter, Order, SelectCache, SelectView};
    use criterion::Criterion;

    use super::plate::{self, BODY, R_SMALL};

    type Selector = fn(&SelectView<'_>) -> usize;

    /// `faces().normal("+z").largest()`: the top face.
    fn top(v: &SelectView<'_>) -> usize {
        let f = select::entities(v, BODY, TopoKind::Face).unwrap();
        let f = select::filter(
            v,
            &f,
            &Filter::Normal {
                dir: Vec3::Z,
                tol_rad: 1f64.to_radians(),
            },
        )
        .unwrap();
        select::order(v, &f, Order::Largest).unwrap().len()
    }

    /// `faces().kind("cylinder").radius(0.8)`: half of the hole walls.
    fn small_holes(v: &SelectView<'_>) -> usize {
        let f = select::entities(v, BODY, TopoKind::Face).unwrap();
        let f = select::filter(v, &f, &Filter::Class(GeomClass::Cylinder)).unwrap();
        select::filter(
            v,
            &f,
            &Filter::Radius {
                r: R_SMALL,
                tol: 1e-6,
            },
        )
        .unwrap()
        .len()
    }

    /// `faces().nearest(p)` for a point inside the plate.
    fn nearest(v: &SelectView<'_>) -> usize {
        let f = select::entities(v, BODY, TopoKind::Face).unwrap();
        let h = select::nearest(v, &f, Point3::new(201.0, 199.0, 5.0)).unwrap();
        h.map_or(0, |h| h.index as usize)
    }

    /// `faces().largest()` over all 10 006 faces (every area).
    fn largest_of_all(v: &SelectView<'_>) -> usize {
        let f = select::entities(v, BODY, TopoKind::Face).unwrap();
        select::order(v, &f, Order::Largest).unwrap().len()
    }

    /// `edges().parallel("z")`: the hole seams and the plate's vertical edges.
    fn vertical_edges(v: &SelectView<'_>) -> usize {
        let e = select::entities(v, BODY, TopoKind::Edge).unwrap();
        select::filter(
            v,
            &e,
            &Filter::Parallel {
                dir: Vec3::Z,
                tol_rad: select::ANGLE_TOL,
            },
        )
        .unwrap()
        .len()
    }

    pub fn bench(c: &mut Criterion) {
        let k = amg_doc::naming::default_kernel();
        let shape = plate::plate(k, 100);
        assert_eq!(shape.count(amg_brep::SubKind::Face), 10_006);
        let eval = plate::evaluated(&shape);
        let selectors: [(&str, Selector); 5] = [
            ("normal-largest", top),
            ("kind-radius", small_holes),
            ("nearest", nearest),
            ("largest-of-all", largest_of_all),
            ("edges-parallel", vertical_edges),
        ];
        let mut g = c.benchmark_group("budget/scr-select-10k");
        g.sample_size(20);
        for (name, f) in selectors {
            g.bench_function(format!("{name}/cold"), |b| {
                b.iter(|| {
                    let v = SelectView::new(&eval, k, eval.revision);
                    black_box(f(&v))
                });
            });
            let cache = Arc::new(SelectCache::new());
            black_box(f(&SelectView::with_cache(
                &eval,
                k,
                eval.revision,
                Arc::clone(&cache),
            )));
            g.bench_function(format!("{name}/warm"), |b| {
                b.iter(|| {
                    let v = SelectView::with_cache(&eval, k, eval.revision, Arc::clone(&cache));
                    black_box(f(&v))
                });
            });
        }
        g.finish();
    }
}

#[cfg(feature = "occt")]
criterion::criterion_group!(benches, run::bench);
#[cfg(feature = "occt")]
criterion::criterion_main!(benches);

#[cfg(not(feature = "occt"))]
fn main() {
    eprintln!("benches/select.rs needs the `occt` feature");
}
