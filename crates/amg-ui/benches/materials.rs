//! MAT-03 Done-when: the material browser's per-frame cost with 5000 materials (budget
//! < 2 ms, S17 performance targets).
//!
//! 5000 generated materials in one user library plus the built-in library, all sections
//! expanded (5000+ rows), with a material selected so the property sheet is drawn too.
//! `steady_frame` is a frame without input (the cached rows are drawn); `search_frame` changes
//! the query first (what a keystroke costs). `AMG_STRICT_TIMING=1` asserts the 2 ms budget on the
//! steady frame's median.

#![allow(clippy::expect_used, clippy::unwrap_used, reason = "bench code")]

use std::time::{Duration, Instant};

use amg_materials::{Library, LibraryMeta, LibrarySet, MaterialId, builtin, default_material_id};
use amg_ui::materials::panel::MaterialBrowser;
use amg_ui::panel::Panel;
use amg_ui::testing::AppHarness;
use criterion::{Criterion, criterion_group, criterion_main};

const MATERIALS: usize = 5000;

fn libraries() -> LibrarySet {
    let pla = builtin().material(&default_material_id()).unwrap();
    let mut lib = Library::new(LibraryMeta {
        id: "user.bulk".into(),
        name: "Bulk".into(),
        version: "1".into(),
        data_licence: None,
        description: None,
    });
    for i in 0..MATERIALS {
        let mut m = (**pla).clone();
        m.id = MaterialId::new("user.bulk", &format!("m{i:04}")).unwrap();
        m.name = format!("Bulk material {i:04}");
        lib.upsert_material(m).unwrap();
    }
    let dir = std::env::temp_dir().join("amg-mat03-bench");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    lib.set_path(dir.join("user.bulk.toml"));
    lib.save().unwrap();
    let mut set = LibrarySet::builtin_only();
    assert!(set.load_user_dir(&dir).is_empty());
    set
}

/// One frame of the panel alone in a 320 × 900 pt area.
fn frame(ctx: &egui::Context, panel: &mut MaterialBrowser, h: &mut AppHarness) {
    let input = egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(
            egui::Pos2::ZERO,
            egui::vec2(320.0, 900.0),
        )),
        ..egui::RawInput::default()
    };
    let mut out = ctx.run_ui(input, |ui| h.app_mut().with_cx(|cx| panel.ui(ui, cx)));
    out.textures_delta.clear();
}

fn bench(c: &mut Criterion) {
    let mut h = AppHarness::new();
    h.drive_until_idle();
    let mut panel = MaterialBrowser::with_libraries(libraries());
    panel.select_library_material(&default_material_id());
    let ctx = egui::Context::default();
    for _ in 0..3 {
        frame(&ctx, &mut panel, &mut h);
    }
    assert!(panel.row_count() > MATERIALS, "{} rows", panel.row_count());
    let searches = panel.searches();

    let mut g = c.benchmark_group("material_browser_5000");
    g.bench_function("steady_frame", |b| {
        b.iter(|| frame(&ctx, &mut panel, &mut h));
    });
    assert_eq!(panel.searches(), searches, "steady frames never search");
    let mut flip = false;
    g.bench_function("search_frame", |b| {
        b.iter(|| {
            flip = !flip;
            panel.set_search_text(if flip { "bulk material 1" } else { "bulk" });
            frame(&ctx, &mut panel, &mut h);
        });
    });
    g.finish();
    panel.set_search_text("");
    frame(&ctx, &mut panel, &mut h);

    if std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1") {
        let mut times: Vec<Duration> = (0..200)
            .map(|_| {
                let t = Instant::now();
                frame(&ctx, &mut panel, &mut h);
                t.elapsed()
            })
            .collect();
        times.sort();
        let median = times[times.len() / 2];
        assert!(
            median < Duration::from_millis(2),
            "material browser frame median {median:?} ≥ 2 ms"
        );
    }
}

criterion_group!(benches, bench);
criterion_main!(benches);
