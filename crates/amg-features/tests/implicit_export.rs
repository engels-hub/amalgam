//! IMP-13: `mesh_for_export` and its (graph hash, cell size) cache; implicit bodies through the
//! IO-11 3MF export and back through the IO-02 reader.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    reason = "test code; exact constants"
)]

use std::sync::Arc;
use std::time::{Duration, Instant};

use amg_core::{Point3, Transform};
use amg_doc::stub::SdfGraph;
use amg_doc::{BodyGeom, BodyId, Command, CreatedId, Document, FeatureBox, FeatureId};
use amg_features::implicit::{
    ExportQuality, ImplicitPrimitiveFeature, MeshCache, MeshPurpose, PlacementParams,
    PrimitiveParams, cached_mesh, mesh_for_export, primitive_graph,
};
use amg_features::io::{ExportPrep, ExportRefinement, ExportSelection, scene_from_document};
use amg_implicit::Primitive;
use amg_io::{ExportOptions, Format, ImportOptions, Sink, Source, ValidityPolicy};
use amg_jobs::{CancelToken, JobCtx, JobSystem, JobSystemConfig};
use amg_mesh::{AnalyzeOpts, IndexedMesh, analyze};

fn ctx() -> JobCtx {
    JobCtx::detached()
}

fn sphere(r: f64) -> Arc<SdfGraph> {
    Arc::new(primitive_graph(Primitive::Sphere { r }, &Transform::IDENTITY).unwrap())
}

fn torus(major: f64, minor: f64, at: Point3) -> Arc<SdfGraph> {
    Arc::new(
        primitive_graph(
            Primitive::Torus { major, minor },
            &Transform::from_translation(at),
        )
        .unwrap(),
    )
}

fn watertight(m: &IndexedMesh) {
    let r = analyze(m, &AnalyzeOpts::default(), &ctx()).unwrap();
    assert!(r.is_watertight(), "{r:?}");
    assert_eq!(r.orientation_conflicts, 0);
    assert!(r.volume.unwrap() > 0.0);
}

/// Done-when 2: a second call for the same graph and quality returns the cached `Arc` in
/// < 1 ms; equal graphs built separately (equal hash) share it; another quality meshes anew.
#[test]
fn second_call_returns_the_cached_arc_in_under_a_millisecond() {
    let g = torus(10.0, 3.0, Point3::new(1.0, 2.0, 3.0));
    let t0 = Instant::now();
    let first = mesh_for_export(&g, ExportQuality::Normal, &ctx()).unwrap();
    let t_first = t0.elapsed();
    watertight(&first);
    // The worst of 1 000 repeated calls (each hashes nothing new: the hash is stored).
    let mut worst = Duration::ZERO;
    for _ in 0..1000 {
        let t = Instant::now();
        let again = mesh_for_export(&g, ExportQuality::Normal, &ctx()).unwrap();
        worst = worst.max(t.elapsed());
        assert!(Arc::ptr_eq(&first, &again));
    }
    // A separately built equal graph hits the same entry.
    let twin = torus(10.0, 3.0, Point3::new(1.0, 2.0, 3.0));
    assert!(!Arc::ptr_eq(&g, &twin));
    let t = Instant::now();
    let via_twin = mesh_for_export(&twin, ExportQuality::Normal, &ctx()).unwrap();
    let t_twin = t.elapsed();
    assert!(Arc::ptr_eq(&first, &via_twin));
    println!(
        "IMP-13 DW2: torus 10/3 Normal (0.2 mm): first call {t_first:?} ({} tris), worst of 1000 \
         cached calls {worst:?}, equal graph {t_twin:?}",
        first.tris.len()
    );
    assert!(
        worst < Duration::from_millis(1),
        "cached call took {worst:?}"
    );
    assert!(t_twin < Duration::from_millis(1));
    // Another quality is another mesh; finer has more triangles.
    let draft = mesh_for_export(&g, ExportQuality::Draft, &ctx()).unwrap();
    assert!(!Arc::ptr_eq(&first, &draft));
    watertight(&draft);
    let raw = cached_mesh(&g, 0.2, MeshPurpose::Display, &ctx()).unwrap();
    assert!(
        !Arc::ptr_eq(&first, &raw),
        "display and export meshes are separate entries"
    );
    assert!(
        raw.tris.len() > first.tris.len(),
        "the display mesh is not decimated"
    );
    let stats = MeshCache::shared().stats();
    assert!(stats.hits >= 1001 && stats.entries >= 3, "{stats:?}");
}

#[test]
fn quality_cell_sizes_and_refinement_mapping() {
    assert_eq!(ExportQuality::Draft.cell_size(), 0.4);
    assert_eq!(ExportQuality::Normal.cell_size(), 0.2);
    assert_eq!(ExportQuality::Fine.cell_size(), 0.1);
    let of = |r: ExportRefinement| ExportQuality::from_surface_deviation(r.surface_deviation_mm());
    assert_eq!(of(ExportRefinement::Low), ExportQuality::Draft);
    assert_eq!(of(ExportRefinement::Medium), ExportQuality::Normal);
    assert_eq!(of(ExportRefinement::High), ExportQuality::Fine);
}

#[test]
fn cancelled_or_invalid_requests_store_nothing_and_the_empty_solid_is_empty() {
    let cache = MeshCache::new(1 << 30);
    let g = sphere(5.0);
    let token = CancelToken::new();
    token.cancel();
    let err = cache
        .get_or_mesh(&g, 0.2, MeshPurpose::Export, &JobCtx::with_token(token))
        .unwrap_err();
    assert!(amg_core::Diagnostic::is_cancelled(&err), "{err}");
    assert_eq!(cache.stats().entries, 0);
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(
            cache
                .get_or_mesh(&g, bad, MeshPurpose::Export, &ctx())
                .is_err()
        );
    }
    assert_eq!(cache.stats().entries, 0);
    let empty = cache
        .get_or_mesh(
            &Arc::new(SdfGraph::default()),
            0.2,
            MeshPurpose::Export,
            &ctx(),
        )
        .unwrap();
    assert!(empty.tris.is_empty() && empty.positions.is_empty());
}

#[test]
fn least_recently_used_meshes_leave_beyond_the_budget() {
    let ctx = ctx();
    let probe = MeshCache::new(usize::MAX);
    let one = probe
        .get_or_mesh(&sphere(3.0), 0.4, MeshPurpose::Display, &ctx)
        .unwrap();
    let size = probe.stats().bytes;
    assert!(size > 0 && !one.tris.is_empty());
    // Room for two meshes of about this size (the radii differ a little).
    let cache = MeshCache::new(size * 5 / 2);
    let [a, b, c] = [3.0, 3.01, 3.02].map(sphere);
    let ma = cache
        .get_or_mesh(&a, 0.4, MeshPurpose::Display, &ctx)
        .unwrap();
    cache
        .get_or_mesh(&b, 0.4, MeshPurpose::Display, &ctx)
        .unwrap();
    // Use `a` again, so `b` is the least recently used when `c` arrives.
    assert!(Arc::ptr_eq(
        &ma,
        &cache.get(&a, 0.4, MeshPurpose::Display).unwrap()
    ));
    cache
        .get_or_mesh(&c, 0.4, MeshPurpose::Display, &ctx)
        .unwrap();
    let s = cache.stats();
    assert_eq!(s.entries, 2, "{s:?}");
    assert!(s.bytes <= size * 5 / 2);
    assert!(cache.get(&a, 0.4, MeshPurpose::Display).is_some());
    assert!(cache.get(&b, 0.4, MeshPurpose::Display).is_none());
    assert!(cache.get(&c, 0.4, MeshPurpose::Display).is_some());
    // A mesh larger than the budget is returned but not kept.
    let tiny = MeshCache::new(16);
    assert!(
        !tiny
            .get_or_mesh(&a, 0.4, MeshPurpose::Display, &ctx)
            .unwrap()
            .tris
            .is_empty()
    );
    assert_eq!(tiny.stats().entries, 0);
    tiny.clear();
    cache.clear();
    assert_eq!(cache.stats().entries, 0);
}

fn add(doc: &mut Document, f: FeatureBox) -> FeatureId {
    let root = doc.design().root();
    let out = doc
        .apply(Command::AddFeature {
            at: None,
            feature: f,
            context: root,
            name: None,
        })
        .unwrap();
    match out.created[0] {
        CreatedId::Feature(id) => id,
        ref other => panic!("{other:?}"),
    }
}

/// Done-when 3: an implicit body exported through IO-11 gives a watertight 3MF that the IO-02
/// reader loads back with the same triangle count.
#[test]
fn implicit_body_exports_to_a_watertight_3mf_that_reads_back_with_the_same_triangles() {
    amg_features::implicit::link();
    amg_features::io::link();
    let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
    let mut doc = Document::new("imp13-export");
    let sphere = add(
        &mut doc,
        FeatureBox::new(ImplicitPrimitiveFeature::new(PrimitiveParams::sphere(
            "10 mm",
        ))),
    );
    let torus = add(
        &mut doc,
        FeatureBox::new(ImplicitPrimitiveFeature::placed(
            PrimitiveParams::torus("12 mm", "3 mm"),
            PlacementParams::at(["40 mm", "0 mm", "0 mm"]).rotated(["30 deg", "0 deg", "0 deg"]),
        )),
    );
    doc.recompute_blocking(&jobs).unwrap();
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("imp13-3mf");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    for (name, refinement, quality) in [
        ("draft", ExportRefinement::Low, ExportQuality::Draft),
        ("normal", ExportRefinement::Medium, ExportQuality::Normal),
    ] {
        let prep = ExportPrep {
            refinement: Some(refinement),
            ..ExportPrep::default()
        };
        let t0 = Instant::now();
        let scene = scene_from_document(
            doc.design(),
            doc.evaluated(),
            &ExportSelection::AllVisible,
            &prep,
            &ctx(),
        )
        .unwrap();
        let t_scene = t0.elapsed();
        assert_eq!(scene.objects.len(), 2, "{name}");
        // The scene holds the cached export meshes.
        for (o, f) in scene.objects.iter().zip([sphere, torus]) {
            let BodyGeom::Implicit(g) = &doc
                .evaluated()
                .body(BodyId { origin: f, slot: 0 })
                .unwrap()
                .geom
            else {
                panic!("implicit body")
            };
            let cached = mesh_for_export(g, quality, &ctx()).unwrap();
            assert!(Arc::ptr_eq(&o.mesh, &cached), "{name}");
            watertight(&o.mesh);
        }
        let check = amg_io::check_export(&scene, Format::ThreeMf, &ctx()).unwrap();
        assert!(check.is_valid(), "{name}: {check:?}");
        let path = dir.join(format!("{name}.3mf"));
        let opts = ExportOptions {
            validity: Some(ValidityPolicy::Require),
            ..ExportOptions::default()
        };
        amg_io::export(&scene, Sink::Path(&path), Format::ThreeMf, &opts, &ctx()).unwrap();
        let mut strict = ImportOptions::default();
        strict.threemf.strict = true;
        let back = amg_io::import(Source::Path(&path), None, &strict, &ctx()).unwrap();
        assert_eq!(back.scene.objects.len(), 2, "{name}");
        for (a, b) in scene.objects.iter().zip(&back.scene.objects) {
            assert_eq!(a.mesh.tris.len(), b.mesh.tris.len(), "{name}");
            watertight(&b.mesh);
        }
        println!(
            "IMP-13 DW3 {name}: scene {t_scene:?}, triangles {} + {} written and read back, {} bytes",
            scene.objects[0].mesh.tris.len(),
            scene.objects[1].mesh.tris.len(),
            std::fs::metadata(&path).unwrap().len()
        );
    }
}
