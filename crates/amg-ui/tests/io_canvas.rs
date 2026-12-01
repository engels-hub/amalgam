//! IO-10: canvases (Insert ▸ Canvas, Calibrate) in the real app (`AppHarness`, egui_kittest).
//!
//! - Done-when 1: `a_png_on_the_xy_plane_shows_at_its_stated_size` (and the 96 dpi fallback,
//!   the XZ plane), `two_point_calibration_to_50_mm_measures_50_mm_within_0_1_percent`;
//!   `gpu_canvas_picture_goes_to_the_render_scene` (real `RenderScene`, skipped without a GPU).
//! - Done-when 2: `opacity_and_calibration_undo_redo_and_survive_save_and_load`.
//! - Done-when 3: `a_20_mp_jpeg_decodes_in_a_job_without_long_frames` (frame times printed; the
//!   16 ms bound is asserted under `AMG_STRICT_TIMING=1`, like IO-15).
//! - Browser, visibility, delete, errors: the remaining tests.

#![allow(
    clippy::unwrap_used,
    clippy::float_cmp,
    clippy::expect_used,
    missing_docs,
    reason = "test code"
)]

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use amg_core::{Dir3, Point3};
use amg_doc::ExtKey;
use amg_features::io::canvas::{Canvas, canvases};
use amg_render::{Camera, Projection};
use amg_ui::CmdId;
use amg_ui::io::{CALIBRATE_CMD, CANVAS_CMD, CalibrateTool, CanvasLayer, CanvasTool, PictureState};
use amg_ui::testing::egui_kittest::kittest::Queryable;
use amg_ui::testing::{AppHarness, FakeFileDialog};

// ---- helpers ------------------------------------------------------------------------------

struct Dir(PathBuf);

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn temp_dir(tag: &str) -> Dir {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let d = std::env::temp_dir().join(format!("amg-io10-{tag}-{}-{nanos}", std::process::id()));
    std::fs::create_dir_all(&d).unwrap();
    Dir(d)
}

fn harness() -> (AppHarness, Arc<FakeFileDialog>) {
    let mut h = AppHarness::new();
    let fake = FakeFileDialog::new();
    h.app_mut().set_file_dialog_backend(fake.clone());
    h.drive_until_idle();
    top_view(&mut h);
    (h, fake)
}

/// Looks straight down on the XY plane from 150 mm.
fn top_view(h: &mut AppHarness) {
    h.app_mut().active_document_mut().camera = Camera {
        eye: Point3::new(0.0, 0.0, 150.0),
        target: Point3::ZERO,
        up: Dir3::Y,
        projection: Projection::Perspective { fov_y: 0.8 },
    };
    h.drive_until_idle();
}

fn crc32(data: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in data {
        c ^= u32::from(b);
        for _ in 0..8 {
            c = if c & 1 == 1 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
        }
    }
    !c
}

/// A `w` × `h` PNG, white with black 5 × 5 dots centred on `dots`, with a `pHYs` chunk of
/// `dpi` when given.
fn png(w: u32, h: u32, dots: &[[u32; 2]], dpi: Option<f64>) -> Vec<u8> {
    let img = image::RgbaImage::from_fn(w, h, |x, y| {
        let dot = dots
            .iter()
            .any(|d| x.abs_diff(d[0]) <= 2 && y.abs_diff(d[1]) <= 2);
        if dot {
            image::Rgba([0, 0, 0, 255])
        } else {
            image::Rgba([255, 255, 255, 255])
        }
    });
    let mut out = Vec::new();
    img.write_to(&mut std::io::Cursor::new(&mut out), image::ImageFormat::Png)
        .unwrap();
    let Some(dpi) = dpi else { return out };
    let ppm = (dpi / 0.0254).round() as u32;
    let mut data = ppm.to_be_bytes().to_vec();
    data.extend_from_slice(&ppm.to_be_bytes());
    data.push(1);
    let mut chunk = 9u32.to_be_bytes().to_vec();
    let mut body = b"pHYs".to_vec();
    body.extend_from_slice(&data);
    chunk.extend_from_slice(&body);
    chunk.extend_from_slice(&crc32(&body).to_be_bytes());
    let ihdr_end = 8 + 12 + 13;
    let mut with = out[..ihdr_end].to_vec();
    with.extend_from_slice(&chunk);
    with.extend_from_slice(&out[ihdr_end..]);
    with
}

fn write(dir: &Path, name: &str, bytes: &[u8]) -> PathBuf {
    let p = dir.join(name);
    std::fs::write(&p, bytes).unwrap();
    p
}

/// Steps frames until `f` holds; panics after `secs`.
fn wait(h: &mut AppHarness, secs: u64, what: &str, mut f: impl FnMut(&mut AppHarness) -> bool) {
    let t = Instant::now();
    loop {
        h.kittest().step();
        if f(h) {
            return;
        }
        assert!(t.elapsed() < Duration::from_secs(secs), "timed out: {what}");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn click(h: &mut AppHarness, label: &str) {
    h.kittest().step();
    h.kittest().get_by_label(label).click();
    h.kittest().step();
}

fn tool(h: &mut AppHarness) -> &mut CanvasTool {
    h.app_mut()
        .active_tool_as::<CanvasTool>()
        .expect("Canvas tool")
}

fn draft_ready(h: &mut AppHarness) -> bool {
    h.app_mut()
        .active_tool_as::<CanvasTool>()
        .is_some_and(|t| t.draft().is_some() && !t.is_reading())
}

fn records(h: &AppHarness) -> Vec<(ExtKey, Canvas)> {
    canvases(h.document().design())
        .into_iter()
        .map(|(k, r)| (k, r.unwrap()))
        .collect()
}

fn layer(h: &AppHarness) -> &CanvasLayer {
    h.app().doc_layer::<CanvasLayer>().expect("canvas layer")
}

/// Runs Insert ▸ Canvas with `file` and returns once the dialog has its draft.
fn start_insert(h: &mut AppHarness, fake: &FakeFileDialog, file: &Path) {
    fake.answer(Some(file.to_owned()));
    h.run_command(CANVAS_CMD);
    wait(h, 60, "picture read", draft_ready);
}

/// Inserts `file` with the dialog's defaults (OK). Returns the new record.
fn insert(h: &mut AppHarness, fake: &FakeFileDialog, file: &Path) -> (ExtKey, Canvas) {
    let before = records(h).len();
    start_insert(h, fake, file);
    click(h, "OK");
    h.drive_until_idle();
    let list = records(h);
    assert_eq!(list.len(), before + 1, "one canvas added");
    list.last().cloned().unwrap()
}

fn close(a: Point3, b: Point3, tol: f64) -> bool {
    (a - b).length() <= tol
}

// ---- Done-when 1 ----------------------------------------------------------------------------

#[test]
fn a_png_on_the_xy_plane_shows_at_its_stated_size() {
    let dir = temp_dir("size");
    let (mut h, fake) = harness();
    // 400 × 200 px at 254 dpi: 0.1 mm per pixel, 40 × 20 mm.
    let file = write(&dir.0, "plan.png", &png(400, 200, &[], Some(254.0)));
    let (key, c) = insert(&mut h, &fake, &file);
    assert_eq!(c.name, "plan");
    assert_eq!(c.image.width, 400);
    assert_eq!(c.image.height, 200);
    assert!((c.mm_per_px - 0.1).abs() < 1e-6, "{}", c.mm_per_px);
    assert_eq!(c.opacity, 0.5, "Fusion's default opacity");
    let [w, hgt] = c.size_mm();
    println!("IO-10 DW1: 400 × 200 px PNG at 254 dpi inserted at {w:.6} × {hgt:.6} mm");
    assert!((w - 40.0).abs() < 1e-3 && (hgt - 20.0).abs() < 1e-3);
    assert_eq!(h.document().undo_label(), Some("Canvas"));

    // The view draws it: one image plane on the XY plane, centred on the origin.
    let shown = layer(&h).shown().to_vec();
    assert_eq!(shown.len(), 1);
    assert_eq!(shown[0].key.as_ref(), Some(&key));
    assert_eq!(shown[0].picture, PictureState::Ready([400, 200]));
    let want = [
        Point3::new(-20.0, 10.0, 0.0),
        Point3::new(20.0, 10.0, 0.0),
        Point3::new(20.0, -10.0, 0.0),
        Point3::new(-20.0, -10.0, 0.0),
    ];
    let drawn = h.scene().drawn_images().to_vec();
    assert_eq!(drawn.len(), 1, "one image plane");
    assert_eq!(drawn[0].size, [400, 200]);
    assert_eq!(drawn[0].opacity, 0.5);
    for (got, want) in drawn[0].corners.iter().zip(want) {
        assert!(close(*got, want, 1e-3), "{got:?} vs {want:?}");
    }
    // In the browser (the folder starts collapsed).
    assert!(h.kittest().query_by_label("Canvases").is_some());

    // Without a stated resolution: 96 dpi, on the XZ plane chosen in the dialog.
    let plain = write(&dir.0, "photo.png", &png(96, 48, &[], None));
    start_insert(&mut h, &fake, &plain);
    click(&mut h, "XZ");
    h.drive_until_idle();
    click(&mut h, "OK");
    h.drive_until_idle();
    let (_, c2) = records(&h).pop().unwrap();
    let [w, hgt] = c2.size_mm();
    assert!(
        (w - 25.4).abs() < 1e-9 && (hgt - 12.7).abs() < 1e-9,
        "{w} × {hgt}"
    );
    assert_eq!(c2.plane, amg_core::Plane::XZ);
    let k = c2.corners(&amg_core::Plane::XZ);
    assert!(
        k.iter().all(|p| p.y.abs() < 1e-12),
        "on the XZ plane: {k:?}"
    );
    assert_eq!(h.scene().drawn_images().len(), 2);
}

#[test]
fn two_point_calibration_to_50_mm_measures_50_mm_within_0_1_percent() {
    let dir = temp_dir("calibrate");
    let (mut h, fake) = harness();
    // Two marks 280 px apart; at 96 dpi the canvas starts at 74.083 mm between them.
    let (ma, mb) = ([60u32, 100u32], [340u32, 100u32]);
    let file = write(&dir.0, "marks.png", &png(400, 200, &[ma, mb], None));
    let (key, c) = insert(&mut h, &fake, &file);
    let centre = |m: [u32; 2]| [f64::from(m[0]) + 0.5, f64::from(m[1]) + 0.5];
    let (a, b) = (centre(ma), centre(mb));
    let before = c.distance_mm(a, b);

    h.run_command(CALIBRATE_CMD);
    assert_eq!(h.app().active_tool(), Some(CALIBRATE_CMD));
    // The only canvas is chosen at once; click the two marks in the view.
    let plane = amg_core::Plane::XY;
    h.click_world(c.world_of(&plane, a));
    h.click_world(c.world_of(&plane, b));
    h.drive_until_idle();
    let t = h.app_mut().active_tool_as::<CalibrateTool>().unwrap();
    assert_eq!(t.target(), Some(&key));
    let (pa, pb) = t.points();
    let (pa, pb) = (pa.unwrap(), pb.unwrap());
    println!(
        "IO-10 DW1: clicked picture points {pa:?}, {pb:?} for the marks {a:?}, {b:?}; the field shows `{}`",
        t.distance_text()
    );
    assert!(
        t.distance_text().starts_with("74.08"),
        "{}",
        t.distance_text()
    );
    let design = h.document().design().clone();
    h.app_mut()
        .active_tool_as::<CalibrateTool>()
        .unwrap()
        .set_distance_text("50 mm", &design);
    click(&mut h, "OK");
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
    assert_eq!(h.document().undo_label(), Some("Calibrate Canvas"));

    let (_, after) = records(&h).pop().unwrap();
    let cal = after.calibration.expect("calibration stored");
    assert_eq!(cal.distance, 50.0);
    // The marks themselves, measured on the calibrated canvas.
    let measured = (after.world_of(&plane, b) - after.world_of(&plane, a)).length();
    let rel = (measured - 50.0).abs() / 50.0;
    println!(
        "IO-10 DW1: before {before:.6} mm, after calibration the marks are {measured:.9} mm apart (relative error {rel:.3e})"
    );
    assert!(rel < 1e-3, "within 0.1 %: {measured}");
    // The first clicked point stayed where it was.
    assert!(close(
        after.world_of(&plane, pa),
        c.world_of(&plane, pa),
        1e-9
    ));
}

#[test]
fn gpu_canvas_picture_goes_to_the_render_scene() {
    if !amg_testkit::gpu_available() {
        eprintln!("no GPU adapter: skipped");
        return;
    }
    use amg_jobs::gpu::{Gpu, GpuConfig};
    let gpu = Gpu::new_blocking(&GpuConfig::from_env()).expect("adapter probed, device opens");
    let rs = Arc::new(Mutex::new(amg_render::RenderScene::default()));
    let dir = temp_dir("gpu");
    let (mut h, fake) = harness();
    h.app_mut()
        .set_scene_backend(Box::new(amg_ui::scene::GpuSceneBackend::shared(
            Arc::clone(&gpu),
            Arc::clone(&rs),
        )));
    h.drive_until_idle();
    let file = write(&dir.0, "gpu.png", &png(64, 32, &[[10, 10]], None));
    insert(&mut h, &fake, &file);
    let drawn = h.scene().drawn_images().to_vec();
    assert_eq!(drawn.len(), 1);
    assert!(
        drawn[0].on_gpu,
        "the image plane went into the view's overlay list"
    );
    assert_eq!(rs.lock().unwrap().image_count(), 1);
    // Deleting the canvas frees the texture once nothing holds the picture.
    let key = records(&h)[0].0.clone();
    h.app_mut()
        .with_cx(|cx| amg_ui::io::canvas::delete(cx, key));
    h.drive_until_idle();
    h.kittest().step();
    assert_eq!(rs.lock().unwrap().image_count(), 0);
}

// ---- Done-when 2 ----------------------------------------------------------------------------

#[test]
fn opacity_and_calibration_undo_redo_and_survive_save_and_load() {
    let dir = temp_dir("save");
    let (mut h, fake) = harness();
    let bytes = png(400, 200, &[[60, 100], [340, 100]], Some(254.0));
    let file = write(&dir.0, "board.png", &bytes);
    let (key, c0) = insert(&mut h, &fake, &file);

    // Opacity through Edit Canvas (browser double click does the same).
    h.app_mut()
        .with_cx(|cx| amg_ui::io::canvas::edit(cx, key.clone()));
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), Some(CANVAS_CMD));
    assert_eq!(tool(&mut h).editing(), Some(&key));
    tool(&mut h).draft_mut().unwrap().opacity = 0.3;
    click(&mut h, "OK");
    h.drive_until_idle();
    assert_eq!(h.document().undo_label(), Some("Edit Canvas"));
    let c1 = records(&h)[0].1.clone();
    assert_eq!(c1.opacity, 0.3);
    assert_eq!(h.scene().drawn_images()[0].opacity, 0.3);

    // Calibration.
    h.run_command(CALIBRATE_CMD);
    let plane = amg_core::Plane::XY;
    h.click_world(c1.world_of(&plane, [60.5, 100.5]));
    h.click_world(c1.world_of(&plane, [340.5, 100.5]));
    h.drive_until_idle();
    let design = h.document().design().clone();
    h.app_mut()
        .active_tool_as::<CalibrateTool>()
        .unwrap()
        .set_distance_text("50 mm", &design);
    click(&mut h, "OK");
    h.drive_until_idle();
    let c2 = records(&h)[0].1.clone();
    assert!(c2.calibration.is_some());
    assert_ne!(c2.mm_per_px, c1.mm_per_px);

    // Undo the calibration, then the opacity; redo both.
    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
    assert_eq!(records(&h)[0].1, c1, "calibration undone");
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
    assert_eq!(records(&h)[0].1, c0, "opacity undone");
    assert_eq!(h.scene().drawn_images()[0].opacity, 0.5);
    h.app_mut().request_redo(doc);
    h.drive_until_idle();
    h.app_mut().request_redo(doc);
    h.drive_until_idle();
    assert_eq!(records(&h)[0].1, c2, "both redone");

    // Save, close, open again.
    let saved = dir.0.join("board.amg");
    fake.answer(Some(saved.clone()));
    h.run_command(CmdId("file.save"));
    h.drive_until_idle();
    assert!(saved.exists());
    h.run_command(CmdId("file.close"));
    h.drive_until_idle();
    assert!(records(&h).is_empty(), "a fresh document");
    h.app_mut().open_path(saved.clone());
    h.drive_until_idle();
    top_view(&mut h);
    let list = records(&h);
    assert_eq!(list.len(), 1);
    assert_eq!(
        list[0].1, c2,
        "opacity and calibration survived the round trip"
    );
    // The picture is stored in the file, byte for byte, and shown again.
    let blob = &list[0].1.image.blob;
    assert_eq!(
        h.app().active_document().blob(blob).map(|b| b.to_vec()),
        Some(bytes.clone())
    );
    wait(&mut h, 30, "picture decoded", |h| {
        layer(h).picture(blob) == Some(PictureState::Ready([400, 200]))
    });
    h.drive_until_idle();
    assert_eq!(h.scene().drawn_images().len(), 1);
    assert_eq!(h.scene().drawn_images()[0].opacity, 0.3);
    let mut zip = zip::ZipArchive::new(std::fs::File::open(&saved).unwrap()).unwrap();
    let mut entry = zip.by_name(&blob.0).unwrap();
    let mut stored = Vec::new();
    std::io::Read::read_to_end(&mut entry, &mut stored).unwrap();
    assert_eq!(stored, bytes);
    // Undo history of the opened file starts clean; the record still undoes as a whole edit.
    assert!(!h.document().is_dirty());
}

// ---- Done-when 3 ----------------------------------------------------------------------------

/// Records how long each `amg_ui.frame` span was entered (the UI thread's frame time).
#[derive(Clone, Default)]
struct FrameTimes(Arc<Mutex<Vec<Duration>>>);

struct Entered(Instant);

impl<S> tracing_subscriber::Layer<S> for FrameTimes
where
    S: tracing::Subscriber + for<'a> tracing_subscriber::registry::LookupSpan<'a>,
{
    fn on_enter(&self, id: &tracing::span::Id, ctx: tracing_subscriber::layer::Context<'_, S>) {
        if let Some(span) = ctx.span(id)
            && span.name() == "amg_ui.frame"
        {
            span.extensions_mut().replace(Entered(Instant::now()));
        }
    }

    fn on_exit(&self, id: &tracing::span::Id, ctx: tracing_subscriber::layer::Context<'_, S>) {
        if let Some(span) = ctx.span(id)
            && let Some(Entered(t)) = span.extensions().get::<Entered>()
        {
            self.0.lock().unwrap().push(t.elapsed());
        }
    }
}

fn strict_timing() -> bool {
    std::env::var("AMG_STRICT_TIMING").as_deref() == Ok("1")
}

#[test]
fn a_20_mp_jpeg_decodes_in_a_job_without_long_frames() {
    use tracing_subscriber::layer::SubscriberExt as _;
    let dir = temp_dir("jpeg");
    // 5472 × 3648 = 19.96 MP (a 20 MP camera frame), smooth gradients plus a grid.
    let (w, hgt) = (5472u32, 3648u32);
    let t = Instant::now();
    let img = image::RgbImage::from_fn(w, hgt, |x, y| {
        let grid = x % 256 < 3 || y % 256 < 3;
        if grid {
            image::Rgb([20, 20, 20])
        } else {
            image::Rgb([(x * 255 / w) as u8, (y * 255 / hgt) as u8, 160])
        }
    });
    let mut bytes = Vec::new();
    image::codecs::jpeg::JpegEncoder::new_with_quality(&mut bytes, 90)
        .encode_image(&img)
        .unwrap();
    drop(img);
    let file = write(&dir.0, "camera.jpg", &bytes);
    println!(
        "generated a {w} × {hgt} JPEG ({} B) in {:?}",
        bytes.len(),
        t.elapsed()
    );

    let times = FrameTimes::default();
    let subscriber = tracing_subscriber::registry().with(times.clone());
    let _guard = tracing::subscriber::set_default(subscriber);
    let (mut h, fake) = harness();
    fake.answer(Some(file.clone()));
    let start = Instant::now();
    h.app_mut().request_command(CANVAS_CMD);
    // Frames from the moment the read job runs (the dialog's own first layout is not the
    // decode's cost).
    wait(&mut h, 30, "read job started", |h| {
        h.app_mut()
            .active_tool_as::<CanvasTool>()
            .is_some_and(|t| t.is_reading())
    });
    times.0.lock().unwrap().clear();
    let mut frames = 0u32;
    wait(&mut h, 300, "20 MP decode", |h| {
        frames += 1;
        draft_ready(h)
    });
    let total = start.elapsed();
    let mut ft = times.0.lock().unwrap().clone();
    ft.sort();
    let max = *ft.last().unwrap();
    let p50 = ft[ft.len() / 2];
    let over = ft
        .iter()
        .filter(|d| **d > Duration::from_millis(16))
        .count();
    println!(
        "IO-10 DW3: 20 MP JPEG read + decode + display copy + upload in {total:?}: {} frames, UI frame p50 {p50:?}, max {max:?}, {over} over 16 ms",
        ft.len()
    );
    assert!(frames > 5, "the decode spans many frames ({frames})");
    let d = tool(&mut h).draft().unwrap().clone();
    assert_eq!((d.image.width, d.image.height), (w, hgt));
    if strict_timing() {
        assert!(max < Duration::from_millis(16), "a frame took {max:?}");
    }
    // The display copy is bounded; OK stores the full picture.
    click(&mut h, "OK");
    h.drive_until_idle();
    let drawn = h.scene().drawn_images().to_vec();
    assert_eq!(drawn.len(), 1);
    assert_eq!(drawn[0].size, [4096, 2731]);
    assert_eq!(records(&h)[0].1.image.width, w);
}

// ---- browser, visibility, delete, errors ----------------------------------------------------

#[test]
fn hide_delete_and_undo_restore_the_picture() {
    let dir = temp_dir("delete");
    let (mut h, fake) = harness();
    let file = write(&dir.0, "sheet.png", &png(50, 50, &[], None));
    let (key, _) = insert(&mut h, &fake, &file);
    h.app_mut()
        .with_cx(|cx| amg_ui::io::canvas::set_visible(cx, key.clone(), false));
    h.drive_until_idle();
    assert!(h.scene().drawn_images().is_empty(), "hidden");
    assert_eq!(h.document().undo_label(), Some("Hide Canvas"));
    h.app_mut()
        .with_cx(|cx| amg_ui::io::canvas::set_visible(cx, key.clone(), true));
    h.drive_until_idle();
    assert_eq!(h.scene().drawn_images().len(), 1, "shown again");
    h.app_mut()
        .with_cx(|cx| amg_ui::io::canvas::rename(cx, key.clone(), "Sheet A"));
    h.drive_until_idle();
    assert_eq!(records(&h)[0].1.name, "Sheet A");
    h.app_mut()
        .with_cx(|cx| amg_ui::io::canvas::delete(cx, key.clone()));
    h.drive_until_idle();
    assert!(records(&h).is_empty());
    assert!(h.scene().drawn_images().is_empty());
    assert!(h.kittest().query_by_label("Canvases").is_none());
    // Undo brings it back; the picture is decoded again from the document's store.
    let doc = h.app().active_document().id;
    h.app_mut().request_undo(doc);
    h.drive_until_idle();
    assert_eq!(records(&h).len(), 1);
    wait(&mut h, 30, "picture shown again", |h| {
        h.scene().drawn_images().len() == 1
    });
}

#[test]
fn a_bad_file_shows_the_error_and_a_cancelled_dialog_inserts_nothing() {
    let dir = temp_dir("errors");
    let (mut h, fake) = harness();
    let bad = write(&dir.0, "notes.png", b"this is not a picture");
    fake.answer(Some(bad));
    h.run_command(CANVAS_CMD);
    h.drive_until_idle();
    assert_eq!(
        h.app().active_tool(),
        Some(CANVAS_CMD),
        "the dialog stays open"
    );
    assert!(tool(&mut h).error().unwrap().contains("not a PNG or JPEG"));
    assert!(tool(&mut h).draft().is_none());
    click(&mut h, "Cancel");
    h.drive_until_idle();
    assert!(records(&h).is_empty());
    // Cancel in the file dialog ends the command.
    fake.answer(None);
    h.run_command(CANVAS_CMD);
    h.drive_until_idle();
    assert_eq!(h.app().active_tool(), None);
    assert!(records(&h).is_empty());
    assert!(!h.document().is_dirty());
    // Calibrate needs a canvas.
    h.run_command(CALIBRATE_CMD);
    assert_eq!(h.app().active_tool(), None);
}

#[test]
fn canvas_commands_are_in_the_insert_menu_and_search() {
    let (mut h, _) = harness();
    h.kittest().get_by_label("INSERT ⏷").click();
    h.kittest().step();
    h.kittest().step();
    assert!(h.kittest().query_by_label_contains("Canvas…").is_some());
    assert!(
        h.kittest()
            .query_by_label_contains("Calibrate Canvas")
            .is_some()
    );
}
