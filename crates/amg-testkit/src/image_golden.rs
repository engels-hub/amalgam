//! Image goldens (S10 RND-09, rendering note §15): `tests/golden/<suite>/<case>.png`.
//!
//! - A pixel *mismatches* when any of its RGBA channels differs from the golden by more than
//!   [`ImageThresholds::channel_tolerance`] (3).
//! - A check fails when more than [`ImageThresholds::max_mismatch_fraction`] (0.1 %) of the
//!   pixels mismatch, or when any channel differs by more than
//!   [`ImageThresholds::max_channel_diff`] (48), or when the sizes differ.
//! - On failure `<case>_actual.png` and `<case>_diff.png` are written to the diff directory
//!   ([`render_diff_dir`], `<target>/render-diff/`; a later pass removes them again).
//! - `AMG_BLESS=1` writes the golden instead of comparing. Render goldens are generated on WARP,
//!   the CI backend, so [`ImageGolden::render`] refuses to bless unless `AMG_WGPU_BACKEND=warp`,
//!   and, like the geometry goldens, when the `CI` variable is set.
//! - A case marked [`ImageGolden::warp_only`] is compared only on WARP (it skips on a hardware
//!   adapter, whose rasterisation may differ beyond the thresholds).
//!
//! Images are tightly packed RGBA8 rows, top row first ([`RgbaRef`]). The testkit does not know
//! the renderer's image type; [`assert_render_golden!`](crate::assert_render_golden) reads the
//! `size` and `pixels` fields of whatever it is given.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use crate::GoldenMismatch;
use crate::env;

/// Comparison thresholds of an image golden (rendering note §15).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImageThresholds {
    /// A pixel mismatches when a channel differs by more than this. Default 3.
    pub channel_tolerance: u8,
    /// The check fails when more than this fraction of the pixels mismatch. Default 0.001.
    pub max_mismatch_fraction: f64,
    /// The check fails when any channel differs by more than this. Default 48.
    pub max_channel_diff: u8,
}

impl Default for ImageThresholds {
    fn default() -> Self {
        ImageThresholds {
            channel_tolerance: 3,
            max_mismatch_fraction: 0.001,
            max_channel_diff: 48,
        }
    }
}

/// A borrowed RGBA8 image: `4 · width · height` bytes, rows top to bottom.
#[derive(Clone, Copy, Debug)]
pub struct RgbaRef<'a> {
    /// Width and height, pixels.
    pub size: [u32; 2],
    /// Tightly packed RGBA8 bytes.
    pub pixels: &'a [u8],
}

impl RgbaRef<'_> {
    fn pixel_count(&self) -> usize {
        self.size[0] as usize * self.size[1] as usize
    }

    fn assert_valid(&self) {
        assert_eq!(
            self.pixels.len(),
            self.pixel_count() * 4,
            "an RGBA8 image of {}x{} needs {} bytes",
            self.size[0],
            self.size[1],
            self.pixel_count() * 4
        );
    }
}

/// How an image differs from its golden.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ImageComparison {
    /// Pixels compared.
    pub pixels: u64,
    /// Pixels with a channel difference above [`ImageThresholds::channel_tolerance`].
    pub mismatched: u64,
    /// The largest channel difference of any pixel.
    pub max_channel_diff: u8,
}

impl ImageComparison {
    /// `mismatched / pixels` (0 for an empty image).
    pub fn mismatch_fraction(&self) -> f64 {
        if self.pixels == 0 {
            0.0
        } else {
            self.mismatched as f64 / self.pixels as f64
        }
    }

    /// Whether the image is within `t`.
    pub fn passes(&self, t: &ImageThresholds) -> bool {
        self.mismatch_fraction() <= t.max_mismatch_fraction
            && self.max_channel_diff <= t.max_channel_diff
    }
}

fn pixel_diff(a: &[u8], b: &[u8]) -> u8 {
    a.iter()
        .zip(b)
        .map(|(x, y)| x.abs_diff(*y))
        .max()
        .unwrap_or(0)
}

/// Compares two images of the same size pixel by pixel.
///
/// # Panics
/// If the sizes differ or a buffer does not match its size.
pub fn compare_images(
    expected: RgbaRef<'_>,
    actual: RgbaRef<'_>,
    t: &ImageThresholds,
) -> ImageComparison {
    expected.assert_valid();
    actual.assert_valid();
    assert_eq!(expected.size, actual.size, "compared images differ in size");
    let mut out = ImageComparison {
        pixels: expected.pixel_count() as u64,
        mismatched: 0,
        max_channel_diff: 0,
    };
    for (e, a) in expected
        .pixels
        .chunks_exact(4)
        .zip(actual.pixels.chunks_exact(4))
    {
        let d = pixel_diff(e, a);
        out.max_channel_diff = out.max_channel_diff.max(d);
        if d > t.channel_tolerance {
            out.mismatched += 1;
        }
    }
    out
}

/// A diff image of two same-size images: matching pixels are the actual image dimmed to a
/// quarter of its brightness; mismatching pixels are red, brighter with the difference; pixels
/// above [`ImageThresholds::max_channel_diff`] are yellow.
///
/// # Panics
/// As [`compare_images`].
pub fn diff_image(expected: RgbaRef<'_>, actual: RgbaRef<'_>, t: &ImageThresholds) -> Vec<u8> {
    expected.assert_valid();
    actual.assert_valid();
    assert_eq!(expected.size, actual.size, "compared images differ in size");
    let mut out = Vec::with_capacity(actual.pixels.len());
    for (e, a) in expected
        .pixels
        .chunks_exact(4)
        .zip(actual.pixels.chunks_exact(4))
    {
        let d = pixel_diff(e, a);
        let px = if d > t.max_channel_diff {
            [255, 255, 0, 255]
        } else if d > t.channel_tolerance {
            [128u8.saturating_add(d.saturating_mul(2)), 0, 0, 255]
        } else {
            let grey = ((u16::from(a[0]) + u16::from(a[1]) + u16::from(a[2])) / 12) as u8;
            [grey, grey, grey, 255]
        };
        out.extend_from_slice(&px);
    }
    out
}

/// Encodes an RGBA8 image as PNG (best compression: goldens live in git).
///
/// # Panics
/// If the buffer does not match its size.
pub fn encode_png(img: RgbaRef<'_>) -> Vec<u8> {
    img.assert_valid();
    let mut bytes = Vec::new();
    {
        let mut enc = png::Encoder::new(&mut bytes, img.size[0], img.size[1]);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        enc.set_compression(png::Compression::High);
        let mut w = enc.write_header().expect("PNG header of a valid image");
        w.write_image_data(img.pixels)
            .expect("PNG data of a valid image");
    }
    bytes
}

/// Decodes a PNG into `(size, RGBA8 pixels)`. 8-bit RGBA and RGB are accepted.
///
/// # Errors
/// A message for an unreadable PNG or another colour type or depth.
pub fn decode_png(bytes: &[u8]) -> Result<([u32; 2], Vec<u8>), String> {
    let dec = png::Decoder::new(std::io::Cursor::new(bytes));
    let mut reader = dec.read_info().map_err(|e| e.to_string())?;
    let len = reader
        .output_buffer_size()
        .ok_or_else(|| "PNG too large".to_owned())?;
    let mut buf = vec![0; len];
    let info = reader.next_frame(&mut buf).map_err(|e| e.to_string())?;
    buf.truncate(info.buffer_size());
    if info.bit_depth != png::BitDepth::Eight {
        return Err(format!("{:?} bit PNG; expected 8 bit", info.bit_depth));
    }
    let pixels = match info.color_type {
        png::ColorType::Rgba => buf,
        png::ColorType::Rgb => buf
            .chunks_exact(3)
            .flat_map(|c| [c[0], c[1], c[2], 255])
            .collect(),
        other => return Err(format!("{other:?} PNG; expected RGBA or RGB")),
    };
    Ok(([info.width, info.height], pixels))
}

/// `<target>/render-diff`: where failed image checks write `<case>_actual.png` and
/// `<case>_diff.png`. `<target>` is the cargo target directory of the running test binary
/// (`<target>/<profile>/deps/<test>.exe`), else `CARGO_TARGET_DIR`, else `<workspace>/target`.
pub fn render_diff_dir() -> PathBuf {
    let from_exe = std::env::current_exe().ok().and_then(|exe| {
        let deps = exe.parent()?;
        (deps.file_name()? == "deps")
            .then(|| deps.parent()?.parent().map(Path::to_path_buf))
            .flatten()
    });
    let target = from_exe
        .or_else(|| {
            std::env::var_os("CARGO_TARGET_DIR")
                .filter(|v| !v.is_empty())
                .map(|v| crate::workspace_root().join(v))
        })
        .unwrap_or_else(|| crate::workspace_root().join("target"));
    target.join("render-diff")
}

/// What a passing [`ImageGolden::check`] did.
#[derive(Clone, Debug, PartialEq)]
pub enum ImageOutcome {
    /// Compared within the thresholds.
    Matched(ImageComparison),
    /// `AMG_BLESS=1` (or [`ImageGolden::with_bless`]): the golden was written to this path.
    Blessed(PathBuf),
    /// Not compared (a [`ImageGolden::warp_only`] case on another backend); the reason.
    Skipped(String),
}

/// Where and how image goldens are checked. [`ImageGolden::render`] is the configuration of
/// `tests/golden/render` from the environment; [`ImageGolden::new`] an explicit one (tests of
/// the harness itself).
#[derive(Clone, Debug)]
pub struct ImageGolden {
    dir: PathBuf,
    diff_dir: PathBuf,
    bless: bool,
    bless_refusal: Option<String>,
    thresholds: ImageThresholds,
    warp_only: bool,
    on_warp: bool,
}

/// Name of the golden suite of render images.
pub const RENDER_SUITE: &str = "render";

fn backend_is_warp() -> bool {
    std::env::var(env::WGPU_BACKEND).is_ok_and(|v| v.trim().eq_ignore_ascii_case("warp"))
}

impl ImageGolden {
    /// `tests/golden/render`, diffs to [`render_diff_dir`], default thresholds. Blesses with
    /// `AMG_BLESS=1`, which it refuses (panics) when `CI` is set or `AMG_WGPU_BACKEND` is not
    /// `warp`.
    pub fn render() -> ImageGolden {
        let mut refusal = None;
        if std::env::var_os("CI").is_some_and(|v| !v.is_empty()) {
            refusal = Some(
                "the CI variable is set; bless locally and commit the reviewed files".to_owned(),
            );
        } else if !backend_is_warp() {
            refusal = Some(format!(
                "render goldens are generated on WARP; set {}=warp",
                env::WGPU_BACKEND
            ));
        }
        ImageGolden {
            dir: crate::golden_dir().join(RENDER_SUITE),
            diff_dir: render_diff_dir(),
            bless: env::flag(env::BLESS),
            bless_refusal: refusal,
            thresholds: ImageThresholds::default(),
            warp_only: false,
            on_warp: backend_is_warp(),
        }
    }

    /// Goldens in `dir`, diff images in `diff_dir`, default thresholds, no blessing. Whether
    /// the backend is WARP (for [`ImageGolden::warp_only`]) still comes from `AMG_WGPU_BACKEND`.
    pub fn new(dir: impl Into<PathBuf>, diff_dir: impl Into<PathBuf>) -> ImageGolden {
        ImageGolden {
            dir: dir.into(),
            diff_dir: diff_dir.into(),
            bless: false,
            bless_refusal: None,
            thresholds: ImageThresholds::default(),
            warp_only: false,
            on_warp: backend_is_warp(),
        }
    }

    /// Writes the golden instead of comparing (subject to the refusals of
    /// [`ImageGolden::render`]).
    #[must_use]
    pub fn with_bless(mut self, bless: bool) -> ImageGolden {
        self.bless = bless;
        self
    }

    /// Other thresholds.
    #[must_use]
    pub fn with_thresholds(mut self, t: ImageThresholds) -> ImageGolden {
        self.thresholds = t;
        self
    }

    /// Different diff directory.
    #[must_use]
    pub fn with_diff_dir(mut self, diff_dir: impl Into<PathBuf>) -> ImageGolden {
        self.diff_dir = diff_dir.into();
        self
    }

    /// Compare only on WARP (rendering note §15: a case a hardware adapter renders beyond the
    /// thresholds). Blessing is unaffected.
    #[must_use]
    pub fn warp_only(mut self) -> ImageGolden {
        self.warp_only = true;
        self
    }

    /// Directory of the golden PNGs.
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Directory of the `_actual` / `_diff` PNGs.
    pub fn diff_dir(&self) -> &Path {
        &self.diff_dir
    }

    /// The thresholds.
    pub fn thresholds(&self) -> &ImageThresholds {
        &self.thresholds
    }

    /// Path of the golden of `case`.
    pub fn golden_path(&self, case: &str) -> PathBuf {
        self.dir.join(format!("{case}.png"))
    }

    /// Path of the actual image written when `case` fails.
    pub fn actual_path(&self, case: &str) -> PathBuf {
        self.diff_dir.join(format!("{case}_actual.png"))
    }

    /// Path of the diff image written when `case` fails.
    pub fn diff_path(&self, case: &str) -> PathBuf {
        self.diff_dir.join(format!("{case}_diff.png"))
    }

    /// Compares `img` with the golden of `case` (or blesses it).
    ///
    /// # Errors
    /// [`GoldenMismatch`] when the golden is missing or unreadable, the sizes differ, or the
    /// image is outside the thresholds; the actual and diff images have then been written.
    ///
    /// # Panics
    /// If `case` is not a plain name (`[A-Za-z0-9_.-]`), the buffer does not match its size,
    /// blessing is refused, or a file cannot be written.
    pub fn check(&self, case: &str, img: RgbaRef<'_>) -> Result<ImageOutcome, GoldenMismatch> {
        assert!(
            !case.is_empty()
                && case
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'))
                && !case.starts_with('.'),
            "golden case must be a plain name ([A-Za-z0-9_.-]), got {case:?}"
        );
        img.assert_valid();
        let suite = self
            .dir
            .file_name()
            .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        let golden = self.golden_path(case);
        let mismatch = |details: String| GoldenMismatch {
            suite: suite.clone(),
            case: case.to_owned(),
            details,
        };

        if self.bless {
            if let Some(why) = &self.bless_refusal {
                panic!("refusing to bless {suite}/{case}: {why}");
            }
            std::fs::create_dir_all(&self.dir).expect("create golden image directory");
            std::fs::write(&golden, encode_png(img)).expect("write golden image");
            self.remove_stale(case);
            eprintln!("BLESSED: {}", golden.display());
            return Ok(ImageOutcome::Blessed(golden));
        }
        if self.warp_only && !self.on_warp {
            let why = format!(
                "{suite}/{case} is warp_only and {} is not warp",
                env::WGPU_BACKEND
            );
            eprintln!("SKIP: {why}");
            return Ok(ImageOutcome::Skipped(why));
        }

        let bytes = match std::fs::read(&golden) {
            Ok(b) => b,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                self.write_actual(case, img);
                return Err(mismatch(format!(
                    "{} does not exist; run the test with AMG_BLESS=1 {}=warp to create it \
                     (actual image: {})",
                    golden.display(),
                    env::WGPU_BACKEND,
                    self.actual_path(case).display()
                )));
            }
            Err(e) => return Err(mismatch(format!("cannot read {}: {e}", golden.display()))),
        };
        let (size, pixels) = decode_png(&bytes)
            .map_err(|e| mismatch(format!("cannot decode {}: {e}", golden.display())))?;
        if size != img.size {
            self.write_actual(case, img);
            return Err(mismatch(format!(
                "size {}x{} differs from the golden's {}x{} (actual image: {}; re-bless with \
                 AMG_BLESS=1 if the change is intended)",
                img.size[0],
                img.size[1],
                size[0],
                size[1],
                self.actual_path(case).display()
            )));
        }
        let expected = RgbaRef {
            size,
            pixels: &pixels,
        };
        let cmp = compare_images(expected, img, &self.thresholds);
        if cmp.passes(&self.thresholds) {
            self.remove_stale(case);
            eprintln!(
                "MATCHED {suite}/{case}: {} of {} pixels ({:.4} %) differ by more than {}, \
                 largest channel difference {}",
                cmp.mismatched,
                cmp.pixels,
                cmp.mismatch_fraction() * 100.0,
                self.thresholds.channel_tolerance,
                cmp.max_channel_diff
            );
            return Ok(ImageOutcome::Matched(cmp));
        }
        self.write_actual(case, img);
        let diff = diff_image(expected, img, &self.thresholds);
        std::fs::write(
            self.diff_path(case),
            encode_png(RgbaRef {
                size,
                pixels: &diff,
            }),
        )
        .expect("write diff image");
        let mut details = String::new();
        let _ = write!(
            details,
            "\n  {} of {} pixels ({:.4} %) differ by more than {} (limit {:.4} %)",
            cmp.mismatched,
            cmp.pixels,
            cmp.mismatch_fraction() * 100.0,
            self.thresholds.channel_tolerance,
            self.thresholds.max_mismatch_fraction * 100.0
        );
        let _ = write!(
            details,
            "\n  largest channel difference {} (limit {})",
            cmp.max_channel_diff, self.thresholds.max_channel_diff
        );
        let _ = write!(
            details,
            "\n  golden: {}\n  actual: {}\n  diff:   {}\n  (re-bless with AMG_BLESS=1 {}=warp if \
             the change is intended)",
            golden.display(),
            self.actual_path(case).display(),
            self.diff_path(case).display(),
            env::WGPU_BACKEND
        );
        Err(mismatch(details))
    }

    fn write_actual(&self, case: &str, img: RgbaRef<'_>) {
        std::fs::create_dir_all(&self.diff_dir).expect("create the render diff directory");
        std::fs::write(self.actual_path(case), encode_png(img)).expect("write actual image");
    }

    /// Removes the `_actual` / `_diff` images of an earlier failure of `case`.
    fn remove_stale(&self, case: &str) {
        for p in [self.actual_path(case), self.diff_path(case)] {
            if p.is_file() {
                let _ = std::fs::remove_file(p);
            }
        }
    }
}

/// [`ImageGolden::render`]`.check(case, img)`: compares `img` with
/// `tests/golden/render/<case>.png`, or blesses it with `AMG_BLESS=1` on WARP.
///
/// Prefer [`assert_render_golden!`](crate::assert_render_golden). Name the test functions
/// `gpu_golden_*` so they run in the `gpu` test group and CI's `golden` job.
///
/// # Errors
/// As [`ImageGolden::check`].
pub fn check_render_golden(case: &str, img: RgbaRef<'_>) -> Result<ImageOutcome, GoldenMismatch> {
    ImageGolden::render().check(case, img)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image(size: [u32; 2], f: impl Fn(u32, u32) -> [u8; 4]) -> Vec<u8> {
        let mut out = Vec::new();
        for y in 0..size[1] {
            for x in 0..size[0] {
                out.extend_from_slice(&f(x, y));
            }
        }
        out
    }

    fn rgba(size: [u32; 2], pixels: &[u8]) -> RgbaRef<'_> {
        RgbaRef { size, pixels }
    }

    fn temp_dir(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("amg-testkit-image-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    const SIZE: [u32; 2] = [100, 50]; // 5000 pixels: 0.1 % = 5 pixels

    #[test]
    fn default_thresholds_are_the_notes() {
        let t = ImageThresholds::default();
        assert_eq!(t.channel_tolerance, 3);
        assert!((t.max_mismatch_fraction - 0.001).abs() < 1e-15);
        assert_eq!(t.max_channel_diff, 48);
    }

    #[test]
    fn thresholds_are_applied_as_in_the_note() {
        let t = ImageThresholds::default();
        let base = image(SIZE, |x, y| [(x * 2) as u8, (y * 5) as u8, 90, 255]);
        let same = compare_images(rgba(SIZE, &base), rgba(SIZE, &base), &t);
        assert_eq!((same.mismatched, same.max_channel_diff), (0, 0));
        assert!(same.passes(&t));

        // Every pixel off by 3: no mismatch.
        let off3 = image(SIZE, |x, y| [(x * 2) as u8 + 3, (y * 5) as u8, 87, 255]);
        let c = compare_images(rgba(SIZE, &base), rgba(SIZE, &off3), &t);
        assert_eq!((c.mismatched, c.max_channel_diff), (0, 3));
        assert!(c.passes(&t));

        // 5 pixels (0.1 %) off by 40 pass; 6 fail.
        for (n, pass) in [(5u32, true), (6, false)] {
            let img = image(SIZE, |x, y| {
                let mut p = [(x * 2) as u8, (y * 5) as u8, 90, 255];
                if y == 0 && x < n {
                    p[2] = 130;
                }
                p
            });
            let c = compare_images(rgba(SIZE, &base), rgba(SIZE, &img), &t);
            assert_eq!(c.mismatched, u64::from(n));
            assert_eq!(c.passes(&t), pass, "{n} pixels");
        }

        // One pixel off by 49 fails; by 48 passes.
        for (d, pass) in [(48u8, true), (49, false)] {
            let img = image(SIZE, |x, y| {
                let mut p = [(x * 2) as u8, (y * 5) as u8, 90, 255];
                if (x, y) == (7, 7) {
                    p[2] = 90 + d;
                }
                p
            });
            let c = compare_images(rgba(SIZE, &base), rgba(SIZE, &img), &t);
            assert_eq!((c.mismatched, c.max_channel_diff), (1, d));
            assert_eq!(c.passes(&t), pass, "difference {d}");
        }
    }

    #[test]
    fn png_round_trips() {
        let img = image([7, 3], |x, y| {
            [x as u8 * 30, y as u8 * 80, 17, 200 + x as u8]
        });
        let (size, pixels) = decode_png(&encode_png(rgba([7, 3], &img))).unwrap();
        assert_eq!(size, [7, 3]);
        assert_eq!(pixels, img);
        assert!(decode_png(b"not a png").is_err());
    }

    #[test]
    fn diff_image_marks_mismatches() {
        let t = ImageThresholds::default();
        let a = image([3, 1], |_, _| [100, 100, 100, 255]);
        let b = image([3, 1], |x, _| {
            [100 + [0, 10, 60][x as usize], 100, 100, 255]
        });
        let d = diff_image(rgba([3, 1], &a), rgba([3, 1], &b), &t);
        assert_eq!(&d[0..4], &[25, 25, 25, 255], "match: dimmed actual");
        assert_eq!(&d[4..8], &[148, 0, 0, 255], "mismatch: red");
        assert_eq!(&d[8..12], &[255, 255, 0, 255], "above the limit: yellow");
    }

    #[test]
    fn bless_round_trip_and_failure_files() {
        let root = temp_dir("roundtrip");
        let golden_dir = root.join("render");
        let diffs = root.join("diff");
        let blessing = ImageGolden::new(&golden_dir, &diffs).with_bless(true);
        let checking = ImageGolden::new(&golden_dir, &diffs);
        let a = image(SIZE, |x, y| [x as u8, y as u8, 50, 255]);

        // Missing golden: a mismatch naming the bless command, with the actual image.
        let e = checking.check("case", rgba(SIZE, &a)).unwrap_err();
        assert!(e.details.contains("AMG_BLESS=1"), "{e}");
        assert!(checking.actual_path("case").is_file());

        // Bless, then the same image matches and the stale actual image is gone.
        let out = blessing.check("case", rgba(SIZE, &a)).unwrap();
        assert_eq!(out, ImageOutcome::Blessed(golden_dir.join("case.png")));
        assert!(!checking.actual_path("case").exists());
        assert!(matches!(
            checking.check("case", rgba(SIZE, &a)),
            Ok(ImageOutcome::Matched(c)) if c.mismatched == 0
        ));

        // A changed image fails and writes actual + diff images of the right size.
        let b = image(SIZE, |x, y| {
            [x as u8, y as u8, if x < 10 { 0 } else { 50 }, 255]
        });
        let e = checking.check("case", rgba(SIZE, &b)).unwrap_err();
        assert!(e.details.contains("500 of 5000 pixels"), "{e}");
        for p in [checking.actual_path("case"), checking.diff_path("case")] {
            let (size, _) = decode_png(&std::fs::read(&p).unwrap()).unwrap();
            assert_eq!(size, SIZE, "{}", p.display());
        }
        let (_, actual) =
            decode_png(&std::fs::read(checking.actual_path("case")).unwrap()).unwrap();
        assert_eq!(actual, b);

        // A size change fails too.
        let small = image([10, 10], |_, _| [0, 0, 0, 255]);
        let e = checking.check("case", rgba([10, 10], &small)).unwrap_err();
        assert!(
            e.details.contains("differs from the golden's 100x50"),
            "{e}"
        );

        // Re-blessing the change makes it pass and clears the failure files.
        blessing.check("case", rgba(SIZE, &b)).unwrap();
        assert!(matches!(
            checking.check("case", rgba(SIZE, &b)),
            Ok(ImageOutcome::Matched(_))
        ));
        assert!(!checking.diff_path("case").exists());
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn warp_only_skips_off_warp() {
        let root = temp_dir("warp-only");
        let mut g = ImageGolden::new(root.join("render"), root.join("diff")).warp_only();
        let a = image([2, 2], |_, _| [1, 2, 3, 255]);
        g.on_warp = false;
        assert!(matches!(
            g.check("missing", rgba([2, 2], &a)),
            Ok(ImageOutcome::Skipped(_))
        ));
        g.on_warp = true;
        assert!(g.check("missing", rgba([2, 2], &a)).is_err());
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn render_refuses_to_bless_off_warp_or_on_ci() {
        let mut g = ImageGolden::render().with_bless(true);
        g.bless_refusal = Some("test".into());
        let a = image([1, 1], |_, _| [0, 0, 0, 255]);
        let r = std::panic::catch_unwind(|| g.check("never_written", rgba([1, 1], &a)));
        assert!(r.is_err());
        assert!(!g.golden_path("never_written").exists());
    }

    #[test]
    fn diff_dir_is_under_the_target_directory() {
        let d = render_diff_dir();
        assert!(d.ends_with("render-diff"), "{}", d.display());
        let target = d.parent().unwrap();
        assert!(
            target.join("debug").is_dir() || target.join("release").is_dir(),
            "{} is not a cargo target directory",
            target.display()
        );
    }

    #[test]
    #[should_panic(expected = "plain name")]
    fn case_names_are_plain() {
        let g = ImageGolden::new("x", "y");
        let a = [0u8; 4];
        let _ = g.check("../escape", rgba([1, 1], &a));
    }
}
