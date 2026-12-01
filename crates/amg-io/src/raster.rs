//! PNG / JPEG raster images (S12 §11, IO-10): the pictures of canvases.
//!
//! - [`RasterFormat::sniff`] tells PNG and JPEG apart by their signature.
//! - [`decode_raster`] decodes to 8-bit RGBA, row 0 at the top, with the EXIF orientation of a
//!   JPEG applied (photos taken upright show upright). Runs inside a job: it checks for cancel
//!   before and after the decode (the `image` decoders themselves cannot be interrupted).
//! - The file's resolution ([`Raster::dpi`]) comes from a PNG `pHYs` chunk or a JPEG JFIF
//!   `APP0` density, when the file states one in physical units. Canvases use it for their
//!   initial size.
//! - [`downscale`] makes the display copy that goes to the GPU (the canvas record keeps the
//!   original pixel size for its geometry).
//!
//! Decoding uses the `image` crate with only its `png` and `jpeg` (zune-jpeg) features.

use std::io::Cursor;

use amg_core::{Diagnostic, Severity};
use amg_jobs::JobCtx;
use image::{DynamicImage, ImageDecoder, ImageReader};

/// A raster format canvases accept.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum RasterFormat {
    /// Portable Network Graphics.
    Png,
    /// JPEG (JFIF / EXIF).
    Jpeg,
}

impl RasterFormat {
    /// The format of a file starting with `head`, if it is PNG or JPEG.
    pub fn sniff(head: &[u8]) -> Option<RasterFormat> {
        if head.starts_with(b"\x89PNG\r\n\x1a\n") {
            Some(RasterFormat::Png)
        } else if head.starts_with(&[0xFF, 0xD8, 0xFF]) {
            Some(RasterFormat::Jpeg)
        } else {
            None
        }
    }

    /// File extension without the dot (`png`, `jpg`).
    pub fn extension(self) -> &'static str {
        match self {
            RasterFormat::Png => "png",
            RasterFormat::Jpeg => "jpg",
        }
    }

    /// Display name (`PNG`, `JPEG`).
    pub fn name(self) -> &'static str {
        match self {
            RasterFormat::Png => "PNG",
            RasterFormat::Jpeg => "JPEG",
        }
    }

    fn image_format(self) -> image::ImageFormat {
        match self {
            RasterFormat::Png => image::ImageFormat::Png,
            RasterFormat::Jpeg => image::ImageFormat::Jpeg,
        }
    }
}

/// Limits of [`decode_raster`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct RasterLimits {
    /// Width × height (default 256 M pixels: 1 GiB of RGBA).
    pub max_pixels: u64,
}

impl Default for RasterLimits {
    fn default() -> Self {
        RasterLimits {
            max_pixels: 1 << 28,
        }
    }
}

/// A decoded image: 8-bit sRGB RGBA, row 0 at the top.
#[derive(Clone, PartialEq)]
pub struct Raster {
    /// The file's format.
    pub format: RasterFormat,
    /// Width in pixels (after the EXIF orientation).
    pub width: u32,
    /// Height in pixels (after the EXIF orientation).
    pub height: u32,
    /// `4 × width × height` bytes, unpremultiplied alpha.
    pub rgba: Vec<u8>,
    /// The resolution the file states, pixels per inch (horizontal), if any.
    pub dpi: Option<f64>,
}

impl std::fmt::Debug for Raster {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Raster")
            .field("format", &self.format)
            .field("width", &self.width)
            .field("height", &self.height)
            .field("dpi", &self.dpi)
            .finish_non_exhaustive()
    }
}

impl Raster {
    /// The RGBA bytes of the pixel at column `x`, row `y` (`None` outside the image).
    pub fn pixel(&self, x: u32, y: u32) -> Option<[u8; 4]> {
        if x >= self.width || y >= self.height {
            return None;
        }
        let i = 4 * (y as usize * self.width as usize + x as usize);
        let p = self.rgba.get(i..i + 4)?;
        Some([p[0], p[1], p[2], p[3]])
    }
}

/// Why an image cannot be decoded.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum RasterError {
    /// Neither PNG nor JPEG.
    #[error("not a PNG or JPEG image")]
    UnknownFormat,
    /// The file is damaged or uses something the decoder does not support.
    #[error("{} image cannot be decoded: {message}", format.name())]
    Malformed {
        /// Format.
        format: RasterFormat,
        /// The decoder's message.
        message: String,
    },
    /// Too many pixels.
    #[error("image of {width} × {height} pixels exceeds the limit of {limit} pixels")]
    LimitExceeded {
        /// Width.
        width: u32,
        /// Height.
        height: u32,
        /// [`RasterLimits::max_pixels`].
        limit: u64,
    },
    /// The job was cancelled.
    #[error("cancelled")]
    Cancelled,
}

impl From<amg_core::Cancelled> for RasterError {
    fn from(_: amg_core::Cancelled) -> Self {
        RasterError::Cancelled
    }
}

impl Diagnostic for RasterError {
    fn user_message(&self) -> String {
        match self {
            RasterError::UnknownFormat => "The file is not a PNG or JPEG image.".into(),
            RasterError::Malformed { format, .. } => {
                format!("The {} image is damaged or not supported.", format.name())
            }
            RasterError::LimitExceeded { width, height, .. } => {
                format!("The image is too large ({width} × {height} pixels).")
            }
            RasterError::Cancelled => "Cancelled.".into(),
        }
    }

    fn hint(&self) -> Option<String> {
        let h = match self {
            RasterError::UnknownFormat => "Save the picture as PNG or JPEG first.",
            RasterError::Malformed { .. } => "Open and save the picture again in an image editor.",
            RasterError::LimitExceeded { .. } => "Reduce the picture's size in an image editor.",
            RasterError::Cancelled => return None,
        };
        Some(h.to_owned())
    }

    fn severity(&self) -> Severity {
        match self {
            RasterError::Cancelled => Severity::Info,
            _ => Severity::Error,
        }
    }

    fn is_cancelled(&self) -> bool {
        matches!(self, RasterError::Cancelled)
    }
}

fn malformed(format: RasterFormat, e: &image::ImageError) -> RasterError {
    RasterError::Malformed {
        format,
        message: e.to_string(),
    }
}

/// Decodes a PNG or JPEG file held in memory. Runs inside a job.
///
/// # Errors
/// [`RasterError::UnknownFormat`], [`RasterError::Malformed`],
/// [`RasterError::LimitExceeded`] (checked from the header, before any pixel is decoded) or
/// [`RasterError::Cancelled`].
pub fn decode_raster(
    bytes: &[u8],
    limits: &RasterLimits,
    ctx: &JobCtx,
) -> Result<Raster, RasterError> {
    ctx.checkpoint()?;
    let format = RasterFormat::sniff(bytes).ok_or(RasterError::UnknownFormat)?;
    let mut reader = ImageReader::with_format(Cursor::new(bytes), format.image_format());
    // Our own pixel limit is checked below; the decoder's allocation limit must not refuse a
    // picture that passes it.
    reader.no_limits();
    let mut decoder = reader.into_decoder().map_err(|e| malformed(format, &e))?;
    let (w, h) = decoder.dimensions();
    if u64::from(w) * u64::from(h) > limits.max_pixels {
        return Err(RasterError::LimitExceeded {
            width: w,
            height: h,
            limit: limits.max_pixels,
        });
    }
    let orientation = decoder
        .orientation()
        .unwrap_or(image::metadata::Orientation::NoTransforms);
    let mut img = DynamicImage::from_decoder(decoder).map_err(|e| malformed(format, &e))?;
    ctx.checkpoint()?;
    img.apply_orientation(orientation);
    let rgba = img.into_rgba8();
    ctx.checkpoint()?;
    Ok(Raster {
        format,
        width: rgba.width(),
        height: rgba.height(),
        rgba: rgba.into_raw(),
        dpi: stated_dpi(format, bytes),
    })
}

/// A copy of `r` whose longer side is at most `max_side` pixels (aspect kept, at least 1 × 1),
/// or `None` if `r` already fits. Box-filtered (`image::imageops::thumbnail`).
pub fn downscale(r: &Raster, max_side: u32) -> Option<Raster> {
    let max_side = max_side.max(1);
    let long = r.width.max(r.height);
    if long <= max_side {
        return None;
    }
    let scale = f64::from(max_side) / f64::from(long);
    let w = ((f64::from(r.width) * scale).round() as u32).clamp(1, max_side);
    let h = ((f64::from(r.height) * scale).round() as u32).clamp(1, max_side);
    let src = image::RgbaImage::from_raw(r.width, r.height, r.rgba.clone())?;
    let small = image::imageops::thumbnail(&src, w, h);
    Some(Raster {
        format: r.format,
        width: small.width(),
        height: small.height(),
        rgba: small.into_raw(),
        dpi: r.dpi.map(|d| d * scale),
    })
}

/// The resolution `bytes` states in physical units, pixels per inch.
pub fn stated_dpi(format: RasterFormat, bytes: &[u8]) -> Option<f64> {
    let dpi = match format {
        RasterFormat::Png => png_dpi(bytes),
        RasterFormat::Jpeg => jfif_dpi(bytes),
    }?;
    (dpi.is_finite() && (1.0..=1.0e6).contains(&dpi)).then_some(dpi)
}

/// `pHYs` of a PNG (unit 1: pixels per metre), searched in the chunks before `IDAT`.
fn png_dpi(bytes: &[u8]) -> Option<f64> {
    let mut at = 8usize;
    loop {
        let len = u32::from_be_bytes(bytes.get(at..at + 4)?.try_into().ok()?) as usize;
        let kind = bytes.get(at + 4..at + 8)?;
        let data = bytes.get(at + 8..at.checked_add(8)?.checked_add(len)?)?;
        match kind {
            b"pHYs" if len == 9 => {
                let ppx = u32::from_be_bytes(data[0..4].try_into().ok()?);
                return (data[8] == 1 && ppx > 0).then(|| f64::from(ppx) * 0.0254);
            }
            b"IDAT" | b"IEND" => return None,
            _ => {}
        }
        at = at.checked_add(12)?.checked_add(len)?;
    }
}

/// The JFIF `APP0` density of a JPEG (units 1: dots per inch, 2: dots per cm).
fn jfif_dpi(bytes: &[u8]) -> Option<f64> {
    let mut at = 2usize;
    loop {
        if *bytes.get(at)? != 0xFF {
            return None;
        }
        let marker = *bytes.get(at + 1)?;
        if marker == 0xFF {
            at += 1; // fill byte
            continue;
        }
        // Start of scan / end of image: no more headers.
        if marker == 0xDA || marker == 0xD9 {
            return None;
        }
        let len = usize::from(u16::from_be_bytes(
            bytes.get(at + 2..at + 4)?.try_into().ok()?,
        ));
        let data = bytes.get(at + 4..(at + 2).checked_add(len)?)?;
        if marker == 0xE0 && data.len() >= 12 && data.starts_with(b"JFIF\0") {
            let units = data[7];
            let x = f64::from(u16::from_be_bytes([data[8], data[9]]));
            return match units {
                1 if x > 0.0 => Some(x),
                2 if x > 0.0 => Some(x * 2.54),
                _ => None,
            };
        }
        at = (at + 2).checked_add(len)?;
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::float_cmp, reason = "tests")]

    use super::*;

    /// A `w` × `h` image whose pixel (x, y) is (x, y, x + y, 255) mod 256.
    fn pattern(w: u32, h: u32) -> image::RgbaImage {
        image::RgbaImage::from_fn(w, h, |x, y| {
            image::Rgba([x as u8, y as u8, (x + y) as u8, 255])
        })
    }

    fn png_bytes(img: &image::RgbaImage) -> Vec<u8> {
        let mut out = Vec::new();
        img.write_to(&mut Cursor::new(&mut out), image::ImageFormat::Png)
            .unwrap();
        out
    }

    /// Inserts a `pHYs` chunk (pixels per metre) right after `IHDR`.
    fn with_phys(png: &[u8], ppm: u32) -> Vec<u8> {
        let ihdr_end = 8 + 12 + 13;
        let mut data = Vec::new();
        data.extend_from_slice(&ppm.to_be_bytes());
        data.extend_from_slice(&ppm.to_be_bytes());
        data.push(1);
        let mut chunk = Vec::new();
        chunk.extend_from_slice(&9u32.to_be_bytes());
        chunk.extend_from_slice(b"pHYs");
        chunk.extend_from_slice(&data);
        // The decoder checks chunk CRCs.
        let mut crc_in = b"pHYs".to_vec();
        crc_in.extend_from_slice(&data);
        chunk.extend_from_slice(&crc32(&crc_in).to_be_bytes());
        let mut out = png[..ihdr_end].to_vec();
        out.extend_from_slice(&chunk);
        out.extend_from_slice(&png[ihdr_end..]);
        out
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

    fn jpeg_bytes(img: &image::RgbaImage, quality: u8) -> Vec<u8> {
        let rgb = DynamicImage::ImageRgba8(img.clone()).into_rgb8();
        let mut out = Vec::new();
        image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, quality)
            .encode_image(&rgb)
            .unwrap();
        out
    }

    #[test]
    fn sniffs_png_and_jpeg() {
        let img = pattern(4, 3);
        assert_eq!(
            RasterFormat::sniff(&png_bytes(&img)),
            Some(RasterFormat::Png)
        );
        assert_eq!(
            RasterFormat::sniff(&jpeg_bytes(&img, 90)),
            Some(RasterFormat::Jpeg)
        );
        assert_eq!(RasterFormat::sniff(b"GIF89a"), None);
        assert_eq!(RasterFormat::sniff(b""), None);
    }

    #[test]
    fn png_decodes_exactly_with_row_zero_at_the_top() {
        let img = pattern(37, 21);
        let r = decode_raster(
            &png_bytes(&img),
            &RasterLimits::default(),
            &JobCtx::detached(),
        )
        .unwrap();
        assert_eq!((r.width, r.height, r.format), (37, 21, RasterFormat::Png));
        assert_eq!(r.rgba, img.into_raw());
        assert_eq!(r.pixel(36, 0), Some([36, 0, 36, 255]));
        assert_eq!(r.pixel(0, 20), Some([0, 20, 20, 255]));
        assert_eq!(r.pixel(37, 0), None);
        assert_eq!(r.dpi, None);
    }

    #[test]
    fn png_alpha_and_grey_become_rgba() {
        let grey = image::GrayAlphaImage::from_fn(5, 4, |x, _| image::LumaA([x as u8 * 50, 128]));
        let mut bytes = Vec::new();
        grey.write_to(&mut Cursor::new(&mut bytes), image::ImageFormat::Png)
            .unwrap();
        let r = decode_raster(&bytes, &RasterLimits::default(), &JobCtx::detached()).unwrap();
        assert_eq!(r.pixel(2, 1), Some([100, 100, 100, 128]));
    }

    #[test]
    fn png_phys_gives_the_resolution() {
        // 3937 px/m = 99.9998 dpi.
        let bytes = with_phys(&png_bytes(&pattern(10, 10)), 3937);
        let r = decode_raster(&bytes, &RasterLimits::default(), &JobCtx::detached()).unwrap();
        assert!((r.dpi.unwrap() - 99.9998).abs() < 1e-9, "{:?}", r.dpi);
        assert_eq!(r.width, 10);
    }

    #[test]
    fn jpeg_decodes_close_to_the_source_and_reads_jfif_density() {
        let img = image::RgbaImage::from_fn(64, 48, |x, _| {
            if x < 32 {
                image::Rgba([250, 20, 20, 255])
            } else {
                image::Rgba([20, 20, 250, 255])
            }
        });
        let mut bytes = jpeg_bytes(&img, 95);
        // The encoder writes JFIF with density 1:1 and no units: patch in 300 dpi.
        let app0 = bytes.windows(5).position(|w| w == b"JFIF\0").unwrap();
        bytes[app0 + 7] = 1;
        bytes[app0 + 8..app0 + 10].copy_from_slice(&300u16.to_be_bytes());
        bytes[app0 + 10..app0 + 12].copy_from_slice(&300u16.to_be_bytes());
        let r = decode_raster(&bytes, &RasterLimits::default(), &JobCtx::detached()).unwrap();
        assert_eq!((r.width, r.height, r.format), (64, 48, RasterFormat::Jpeg));
        assert_eq!(r.dpi, Some(300.0));
        let left = r.pixel(8, 24).unwrap();
        let right = r.pixel(56, 24).unwrap();
        assert!(left[0] > 220 && left[2] < 60, "{left:?}");
        assert!(right[2] > 220 && right[0] < 60, "{right:?}");
        // Dots per centimetre.
        bytes[app0 + 7] = 2;
        bytes[app0 + 8..app0 + 10].copy_from_slice(&100u16.to_be_bytes());
        assert!((jfif_dpi(&bytes).unwrap() - 254.0).abs() < 1e-9);
        // No units: no resolution.
        bytes[app0 + 7] = 0;
        assert_eq!(jfif_dpi(&bytes), None);
    }

    #[test]
    fn errors_name_the_problem() {
        let ctx = JobCtx::detached();
        let lim = RasterLimits::default();
        assert!(matches!(
            decode_raster(b"not an image", &lim, &ctx),
            Err(RasterError::UnknownFormat)
        ));
        let mut png = png_bytes(&pattern(8, 8));
        png.truncate(png.len() / 2);
        let e = decode_raster(&png, &lim, &ctx).unwrap_err();
        assert!(
            matches!(
                e,
                RasterError::Malformed {
                    format: RasterFormat::Png,
                    ..
                }
            ),
            "{e:?}"
        );
        assert!(e.hint().is_some() && !e.user_message().is_empty());
        let small = RasterLimits { max_pixels: 63 };
        assert!(matches!(
            decode_raster(&png_bytes(&pattern(8, 8)), &small, &ctx),
            Err(RasterError::LimitExceeded {
                width: 8,
                height: 8,
                limit: 63
            })
        ));
        assert!(decode_raster(&[0xFF, 0xD8, 0xFF, 0x00], &lim, &ctx).is_err());
    }

    #[test]
    fn a_cancelled_job_stops() {
        let token = amg_jobs::CancelToken::new();
        let ctx = JobCtx::with_token(token.clone());
        token.cancel();
        assert!(matches!(
            decode_raster(&png_bytes(&pattern(4, 4)), &RasterLimits::default(), &ctx),
            Err(RasterError::Cancelled)
        ));
    }

    #[test]
    fn downscale_keeps_the_aspect_and_fits() {
        let r = decode_raster(
            &png_bytes(&pattern(300, 120)),
            &RasterLimits::default(),
            &JobCtx::detached(),
        )
        .unwrap();
        assert!(downscale(&r, 300).is_none());
        let s = downscale(&r, 100).unwrap();
        assert_eq!((s.width, s.height), (100, 40));
        assert_eq!(s.rgba.len(), 4 * 100 * 40);
        let tall = downscale(
            &Raster {
                width: 3,
                height: 900,
                rgba: vec![255; 4 * 3 * 900],
                ..r
            },
            90,
        )
        .unwrap();
        assert_eq!((tall.width, tall.height), (1, 90));
    }
}
