//! Canvases (S12 §11, IO-10): a calibrated reference picture on a plane, like Fusion's
//! Insert ▸ Canvas.
//!
//! A canvas is **not a timeline feature**: it is an [`ExtRecord`] of kind [`CANVAS_KIND`],
//! version [`CANVAS_VERSION`], so it gets undo, save/load and `ExtChanged` events from S01:
//! - create: [`Canvas::add_command`] (`Command::AddExt`, one undo step);
//! - edit, calibrate, hide / show, rename: [`Canvas::command`] (`Command::SetExt`, one step);
//! - delete: [`delete_command`].
//!
//! **The picture** is the PNG or JPEG file as it was read, stored once in the container under
//! [`blob_ref`] (`ext/io.canvas/<blake3>.<ext>`, so the same picture inserted twice is one
//! entry, and undo / redo never needs to rewrite it) and listed in [`ExtRecord::blobs`]. The
//! record also keeps the picture's pixel size; the geometry below is in those pixels.
//!
//! **Placement.** Image pixel coordinates `(u, v)` run right and down from the top-left corner
//! of the picture (`0 ≤ u ≤ width`, `0 ≤ v ≤ height`). On the canvas plane they map to
//!
//! ```text
//! d     = ((u − w/2) · s · fx,  (h/2 − v) · s · fy)       s = mm_per_px, f = ±1 (flip)
//! local = center + R(angle) · d                            plane (x, y) coordinates, mm
//! world = plane.origin + local.x · plane.x + local.y · plane.y
//! ```
//!
//! so `center` is where the middle of the picture sits on the plane, `angle` turns it about its
//! middle (counter-clockwise seen from the normal), and the picture is `w · s` × `h · s` mm.
//!
//! **Calibration** ([`Canvas::calibrate`]): two picture points and the real distance between
//! them set `mm_per_px = distance / |b − a|`; the first point keeps its place on the plane.
//! The points and the distance are kept in [`Canvas::calibration`] so the dialog can show them.
//!
//! `amg-doc` has no extension-registration table yet (S01 `ExtRegistration`), so the version
//! check and the migration hook ([`canvas_migrate`]) run in [`Canvas::from_record`], the same
//! way as `inspect.section` and `am.print_setup`.

use amg_core::{Plane, Point2, Point3, Vec2};
use amg_doc::{BlobRef, Command, Design, EntityRef, ExtKey, ExtRecord};
use amg_io::raster::RasterFormat;
use serde::{Deserialize, Serialize};

/// Extension kind of a canvas.
pub const CANVAS_KIND: &str = "io.canvas";
/// Current record version.
pub const CANVAS_VERSION: u32 = 1;
/// Folder of the canvas pictures in the `.amg` container.
pub const CANVAS_BLOB_DIR: &str = "ext/io.canvas/";
/// Fusion's default canvas opacity.
pub const DEFAULT_OPACITY: f64 = 0.5;
/// Resolution assumed for a picture that states none (the CSS pixel), pixels per inch.
pub const FALLBACK_DPI: f64 = 96.0;

/// Why a canvas record or edit is refused.
#[derive(Clone, Debug, PartialEq, thiserror::Error)]
#[non_exhaustive]
pub enum CanvasError {
    /// The record has another kind, an unsupported version or unreadable data.
    #[error("canvas record cannot be read: {0}")]
    Record(String),
    /// A value is out of range.
    #[error("invalid canvas: {0}")]
    Invalid(String),
    /// The two calibration points are (almost) the same picture point.
    #[error("the two calibration points are the same point")]
    CoincidentPoints,
    /// The calibration distance is not a positive length.
    #[error("the calibration distance must be a positive length")]
    BadDistance,
}

impl amg_core::Diagnostic for CanvasError {
    fn hint(&self) -> Option<String> {
        match self {
            CanvasError::CoincidentPoints => {
                Some("Click two points that are far apart on the picture.".into())
            }
            CanvasError::BadDistance => Some("Enter the real distance, e.g. 50 mm.".into()),
            _ => None,
        }
    }
}

/// The stored picture.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CanvasImage {
    /// The container entry ([`blob_ref`]); also listed in the record's `blobs`.
    pub blob: BlobRef,
    /// PNG or JPEG.
    pub format: CanvasFormat,
    /// Width in pixels (after the EXIF orientation).
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// The file name it was inserted from (display only).
    pub file_name: String,
}

/// The picture's format (stored by name, `amg-io` free).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum CanvasFormat {
    /// PNG.
    Png,
    /// JPEG.
    Jpeg,
}

impl From<RasterFormat> for CanvasFormat {
    fn from(f: RasterFormat) -> Self {
        match f {
            RasterFormat::Png => CanvasFormat::Png,
            RasterFormat::Jpeg => CanvasFormat::Jpeg,
        }
    }
}

impl CanvasFormat {
    /// File extension without the dot.
    pub fn extension(self) -> &'static str {
        match self {
            CanvasFormat::Png => "png",
            CanvasFormat::Jpeg => "jpg",
        }
    }
}

/// A 2-point calibration: picture points `a` and `b` (pixels) are `distance` mm apart.
#[derive(Copy, Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Calibration {
    /// First picture point, pixels.
    pub a: [f64; 2],
    /// Second picture point, pixels.
    pub b: [f64; 2],
    /// Their real distance, mm.
    pub distance: f64,
}

/// One canvas (the record's data). See the module docs for the geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Canvas {
    /// Display name (browser row): the picture's file stem by default.
    pub name: String,
    /// Shown.
    pub visible: bool,
    /// The plane the canvas lies on, as it was when last edited (the fallback of `reference`).
    pub plane: Plane,
    /// The origin plane, construction plane or planar face the plane comes from; `None`: a
    /// free plane.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference: Option<EntityRef>,
    /// The picture.
    pub image: CanvasImage,
    /// Where the middle of the picture sits, plane coordinates (mm).
    pub center: [f64; 2],
    /// Rotation about the picture's middle, rad, counter-clockwise seen from the plane normal.
    pub angle: f64,
    /// Size of one picture pixel on the plane, mm.
    pub mm_per_px: f64,
    /// Mirrored left ↔ right.
    pub flip_h: bool,
    /// Mirrored top ↔ bottom.
    pub flip_v: bool,
    /// 0 (invisible) … 1 (opaque).
    pub opacity: f64,
    /// Drawn through bodies (Fusion's "Display through"; see the S12 Interface changes for the
    /// renderer request).
    pub display_through: bool,
    /// The last 2-point calibration.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub calibration: Option<Calibration>,
}

/// The container path of a picture: `ext/io.canvas/<blake3 hex of the bytes>.<ext>`.
pub fn blob_ref(bytes: &[u8], format: CanvasFormat) -> BlobRef {
    BlobRef(format!(
        "{CANVAS_BLOB_DIR}{}.{}",
        blake3::hash(bytes).to_hex(),
        format.extension()
    ))
}

/// Size of one pixel of a picture that states `dpi` (else [`FALLBACK_DPI`]), mm.
pub fn mm_per_px_for(dpi: Option<f64>) -> f64 {
    let dpi = dpi
        .filter(|d| d.is_finite() && *d >= 1.0)
        .unwrap_or(FALLBACK_DPI);
    25.4 / dpi
}

fn rot(v: Vec2, angle: f64) -> Vec2 {
    let (s, c) = angle.sin_cos();
    Vec2::new(c * v.x - s * v.y, s * v.x + c * v.y)
}

impl Canvas {
    /// A visible canvas of `image` on `plane`, centred on the plane's origin, unrotated, at
    /// `mm_per_px`, at the default opacity (50 %), not displayed through.
    pub fn new(
        name: impl Into<String>,
        plane: Plane,
        reference: Option<EntityRef>,
        image: CanvasImage,
        mm_per_px: f64,
    ) -> Canvas {
        Canvas {
            name: name.into(),
            visible: true,
            plane,
            reference,
            image,
            center: [0.0, 0.0],
            angle: 0.0,
            mm_per_px,
            flip_h: false,
            flip_v: false,
            opacity: DEFAULT_OPACITY,
            display_through: false,
            calibration: None,
        }
    }

    /// The picture's size on the plane, mm (width, height).
    pub fn size_mm(&self) -> [f64; 2] {
        [
            f64::from(self.image.width) * self.mm_per_px,
            f64::from(self.image.height) * self.mm_per_px,
        ]
    }

    fn flips(&self) -> Vec2 {
        Vec2::new(
            if self.flip_h { -1.0 } else { 1.0 },
            if self.flip_v { -1.0 } else { 1.0 },
        )
    }

    /// Plane coordinates (mm) of picture point `px` (pixels).
    pub fn local_of(&self, px: [f64; 2]) -> Point2 {
        let (w, h) = (f64::from(self.image.width), f64::from(self.image.height));
        let d = Vec2::new(px[0] - 0.5 * w, 0.5 * h - px[1]) * self.mm_per_px * self.flips();
        Point2::new(self.center[0], self.center[1]) + rot(d, self.angle)
    }

    /// Picture point (pixels) at plane coordinates `local` (mm); the inverse of
    /// [`Canvas::local_of`]. Points outside the picture give coordinates outside
    /// `[0, w] × [0, h]`.
    pub fn px_of_local(&self, local: Point2) -> [f64; 2] {
        let (w, h) = (f64::from(self.image.width), f64::from(self.image.height));
        let d = rot(
            local - Point2::new(self.center[0], self.center[1]),
            -self.angle,
        ) * self.flips()
            / self.mm_per_px;
        [d.x + 0.5 * w, 0.5 * h - d.y]
    }

    /// World point of picture point `px` on `plane` (the canvas plane as resolved now).
    pub fn world_of(&self, plane: &Plane, px: [f64; 2]) -> Point3 {
        plane.to_world(self.local_of(px))
    }

    /// Picture point under world point `p` (projected onto `plane` along its normal).
    pub fn px_of_world(&self, plane: &Plane, p: Point3) -> [f64; 2] {
        self.px_of_local(plane.to_local(p))
    }

    /// Whether picture point `px` is on the picture.
    pub fn contains_px(&self, px: [f64; 2]) -> bool {
        (0.0..=f64::from(self.image.width)).contains(&px[0])
            && (0.0..=f64::from(self.image.height)).contains(&px[1])
    }

    /// The picture's corners on `plane`: top-left, top-right, bottom-right, bottom-left (the
    /// order of S10's `OverlayList::image_plane`: row 0 runs from the first to the second).
    pub fn corners(&self, plane: &Plane) -> [Point3; 4] {
        let (w, h) = (f64::from(self.image.width), f64::from(self.image.height));
        [[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]].map(|px| self.world_of(plane, px))
    }

    /// Distance on the canvas between picture points `a` and `b`, mm.
    pub fn distance_mm(&self, a: [f64; 2], b: [f64; 2]) -> f64 {
        (self.local_of(b) - self.local_of(a)).length()
    }

    /// 2-point calibration: picture points `a` and `b` are `distance` mm apart. Sets
    /// `mm_per_px` and keeps `a` where it is on the plane; records the calibration.
    ///
    /// # Errors
    /// [`CanvasError::CoincidentPoints`] when `a` and `b` are less than 1e-6 pixels apart (or
    /// not finite), [`CanvasError::BadDistance`] for a distance that is not a positive finite
    /// length.
    pub fn calibrate(
        &mut self,
        a: [f64; 2],
        b: [f64; 2],
        distance: f64,
    ) -> Result<(), CanvasError> {
        if !(distance.is_finite() && distance > 0.0) {
            return Err(CanvasError::BadDistance);
        }
        let px = Vec2::new(b[0] - a[0], b[1] - a[1]).length();
        if !(px.is_finite() && px > 1e-6) {
            return Err(CanvasError::CoincidentPoints);
        }
        let keep = self.local_of(a);
        self.mm_per_px = distance / px;
        let moved = self.local_of(a);
        self.center[0] += keep.x - moved.x;
        self.center[1] += keep.y - moved.y;
        self.calibration = Some(Calibration { a, b, distance });
        Ok(())
    }

    /// The canvas plane: `resolve` answers the reference (origin and construction planes,
    /// faces), falling back to the stored plane. The bool is true when the fallback was used
    /// for a reference.
    pub fn resolved_plane(&self, resolve: &dyn Fn(&EntityRef) -> Option<Plane>) -> (Plane, bool) {
        match &self.reference {
            None => (self.plane, false),
            Some(e) => match resolve(e) {
                Some(p) => (p, false),
                None => (self.plane, true),
            },
        }
    }

    /// Checks every number and the plane frame.
    ///
    /// # Errors
    /// [`CanvasError::Invalid`] saying what is wrong.
    pub fn validate(&self) -> Result<(), CanvasError> {
        let bad = |m: &str| Err(CanvasError::Invalid(m.to_owned()));
        if self.image.width == 0 || self.image.height == 0 {
            return bad("the picture is empty");
        }
        if !self.image.blob.0.starts_with(CANVAS_BLOB_DIR) {
            return bad("the picture is not stored under ext/io.canvas/");
        }
        if !(self.mm_per_px.is_finite() && self.mm_per_px > 0.0) {
            return bad("the scale must be positive");
        }
        if !(self.center.iter().all(|c| c.is_finite()) && self.angle.is_finite()) {
            return bad("the position is not finite");
        }
        if !(0.0..=1.0).contains(&self.opacity) {
            return bad("the opacity must be between 0 and 1");
        }
        if let Some(c) = &self.calibration
            && !(c.a.iter().chain(&c.b).all(|v| v.is_finite())
                && c.distance.is_finite()
                && c.distance > 0.0)
        {
            return bad("the calibration is not finite");
        }
        let unit = |v: amg_core::Vec3| v.is_finite() && (v.length() - 1.0).abs() < 1e-9;
        let p = &self.plane;
        if !(p.origin.is_finite() && unit(p.x.get()) && unit(p.y.get()) && unit(p.normal.get())) {
            return bad("the plane is not a finite unit frame");
        }
        Ok(())
    }

    /// The record (kind [`CANVAS_KIND`], version [`CANVAS_VERSION`], the picture's blob).
    ///
    /// Non-finite numbers cannot be stored (`serde_json` writes them as `null`), so
    /// [`Canvas::validate`] should pass first; `from_record` rejects such a record.
    pub fn to_record(&self) -> ExtRecord {
        ExtRecord {
            kind: CANVAS_KIND.to_owned(),
            version: CANVAS_VERSION,
            data: serde_json::to_value(self).unwrap_or(serde_json::Value::Null),
            blobs: vec![self.image.blob.clone()],
        }
    }

    /// Reads a record: kind check, version check (newer → error, older → [`canvas_migrate`]),
    /// decode and [`Canvas::validate`]; the picture must be one of the record's blobs.
    ///
    /// # Errors
    /// [`CanvasError::Record`] or [`CanvasError::Invalid`].
    pub fn from_record(r: &ExtRecord) -> Result<Canvas, CanvasError> {
        let err = |m: String| CanvasError::Record(m);
        if r.kind != CANVAS_KIND {
            return Err(err(format!("kind `{}` is not `{CANVAS_KIND}`", r.kind)));
        }
        if r.version == 0 || r.version > CANVAS_VERSION {
            return Err(err(format!(
                "version {} is not supported (this build reads 1..={CANVAS_VERSION})",
                r.version
            )));
        }
        let data = canvas_migrate(r.version, r.data.clone()).map_err(|e| err(e.to_string()))?;
        let c: Canvas = serde_json::from_value(data).map_err(|e| err(e.to_string()))?;
        if !r.blobs.contains(&c.image.blob) {
            return Err(err("the picture is not among the record's blobs".into()));
        }
        c.validate()?;
        Ok(c)
    }

    /// Creates this canvas as a new record (`Command::AddExt`).
    pub fn add_command(&self) -> Command {
        Command::AddExt {
            record: self.to_record(),
        }
    }

    /// Replaces the record under `key` (edit, calibrate, hide / show, rename).
    pub fn command(&self, key: ExtKey) -> Command {
        Command::SetExt {
            key,
            record: Some(self.to_record()),
        }
    }
}

/// Removes the record under `key`. The picture stays in the open document's blob store, so
/// undo brings it back; a save writes only pictures that records still list.
pub fn delete_command(key: ExtKey) -> Command {
    Command::SetExt { key, record: None }
}

/// Migrates record data from version `from` to [`CANVAS_VERSION`]. Version 1 is current.
///
/// # Errors
/// [`amg_doc::MigrationError`] for versions that never existed or are newer.
pub fn canvas_migrate(
    from: u32,
    raw: serde_json::Value,
) -> Result<serde_json::Value, amg_doc::MigrationError> {
    match from {
        1 => Ok(raw),
        _ => Err(amg_doc::MigrationError(format!(
            "no migration from canvas v{from}"
        ))),
    }
}

/// Every canvas record of `d` in key order, with its decode result.
pub fn canvases(d: &Design) -> Vec<(ExtKey, Result<Canvas, CanvasError>)> {
    d.exts()
        .filter(|(k, _)| k.kind == CANVAS_KIND)
        .map(|(k, r)| (k.clone(), Canvas::from_record(r)))
        .collect()
}

/// A canvas name for a picture file: its stem, made unique in `d` with " (2)", " (3)", ….
pub fn next_name(d: &Design, file_name: &str) -> String {
    let stem = std::path::Path::new(file_name)
        .file_stem()
        .and_then(|s| s.to_str())
        .filter(|s| !s.trim().is_empty())
        .unwrap_or("Canvas")
        .to_owned();
    let names: Vec<String> = canvases(d)
        .into_iter()
        .filter_map(|(_, r)| r.ok().map(|c| c.name))
        .collect();
    if !names.contains(&stem) {
        return stem;
    }
    (2..)
        .map(|n| format!("{stem} ({n})"))
        .find(|n| !names.contains(n))
        .unwrap_or(stem)
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, clippy::float_cmp, reason = "tests")]

    use super::*;
    use amg_core::{Dir3, Tolerance, Vec3};
    use amg_doc::{Document, OriginItem};

    fn image(w: u32, h: u32) -> CanvasImage {
        CanvasImage {
            blob: blob_ref(b"picture", CanvasFormat::Png),
            format: CanvasFormat::Png,
            width: w,
            height: h,
            file_name: "photo.png".into(),
        }
    }

    fn canvas() -> Canvas {
        Canvas::new(
            "photo",
            Plane::XY,
            Some(EntityRef::Origin(OriginItem::XYPlane)),
            image(400, 300),
            0.25,
        )
    }

    fn close(a: Point3, b: Point3) -> bool {
        (a - b).length() < 1e-9
    }

    #[test]
    fn blob_paths_are_content_addressed() {
        let a = blob_ref(b"abc", CanvasFormat::Png);
        assert_eq!(a, blob_ref(b"abc", CanvasFormat::Png));
        assert_ne!(a, blob_ref(b"abd", CanvasFormat::Png));
        assert!(a.0.starts_with("ext/io.canvas/") && a.0.ends_with(".png"));
        assert_eq!(a.0.len(), "ext/io.canvas/".len() + 64 + 4);
        assert!(blob_ref(b"abc", CanvasFormat::Jpeg).0.ends_with(".jpg"));
    }

    #[test]
    fn default_scale_follows_the_stated_resolution() {
        assert!((mm_per_px_for(Some(254.0)) - 0.1).abs() < 1e-15);
        assert!((mm_per_px_for(None) - 25.4 / 96.0).abs() < 1e-15);
        assert!((mm_per_px_for(Some(f64::NAN)) - 25.4 / 96.0).abs() < 1e-15);
    }

    #[test]
    fn a_new_canvas_is_centred_at_its_size() {
        let c = canvas();
        assert_eq!(c.size_mm(), [100.0, 75.0]);
        let k = c.corners(&Plane::XY);
        assert!(close(k[0], Point3::new(-50.0, 37.5, 0.0)), "{k:?}");
        assert!(close(k[1], Point3::new(50.0, 37.5, 0.0)));
        assert!(close(k[2], Point3::new(50.0, -37.5, 0.0)));
        assert!(close(k[3], Point3::new(-50.0, -37.5, 0.0)));
        assert_eq!(c.opacity, 0.5);
    }

    #[test]
    fn pixels_and_world_points_round_trip_under_rotation_flip_and_tilted_planes() {
        let tol = Tolerance::default();
        let n = Dir3::new(Vec3::new(0.3, -0.5, 0.8), &tol).unwrap();
        let plane = Plane::from_normal(Point3::new(12.0, -7.0, 3.0), n);
        let mut c = canvas();
        c.center = [5.0, -2.0];
        c.angle = 0.7;
        c.flip_h = true;
        for flip_v in [false, true] {
            c.flip_v = flip_v;
            for px in [[0.0, 0.0], [400.0, 300.0], [123.4, 56.7], [-20.0, 310.0]] {
                let w = c.world_of(&plane, px);
                let back = c.px_of_world(&plane, w);
                assert!(
                    (back[0] - px[0]).abs() < 1e-9 && (back[1] - px[1]).abs() < 1e-9,
                    "{px:?} → {back:?}"
                );
            }
            // A pixel distance is a plane distance times the scale.
            let d = c.distance_mm([10.0, 20.0], [310.0, 20.0]);
            assert!((d - 300.0 * 0.25).abs() < 1e-12);
        }
        assert!(c.contains_px([0.0, 300.0]) && !c.contains_px([-0.1, 2.0]));
    }

    #[test]
    fn flips_mirror_the_corners() {
        let mut c = canvas();
        c.flip_h = true;
        let k = c.corners(&Plane::XY);
        // The top-left pixel is now on the right.
        assert!(close(k[0], Point3::new(50.0, 37.5, 0.0)));
        c.flip_h = false;
        c.flip_v = true;
        let k = c.corners(&Plane::XY);
        assert!(close(k[0], Point3::new(-50.0, -37.5, 0.0)));
    }

    #[test]
    fn calibration_sets_the_scale_and_keeps_the_first_point() {
        let mut c = canvas();
        c.angle = 0.3;
        c.center = [4.0, 9.0];
        let (a, b) = ([37.25, 211.5], [362.75, 88.0]);
        let before = c.world_of(&Plane::XY, a);
        c.calibrate(a, b, 50.0).unwrap();
        let measured = (c.world_of(&Plane::XY, b) - c.world_of(&Plane::XY, a)).length();
        assert!((measured - 50.0).abs() <= 50.0 * 1e-12, "{measured}");
        assert!(close(c.world_of(&Plane::XY, a), before));
        assert_eq!(
            c.calibration,
            Some(Calibration {
                a,
                b,
                distance: 50.0
            })
        );
        assert_eq!(c.calibrate(a, a, 10.0), Err(CanvasError::CoincidentPoints));
        assert_eq!(c.calibrate(a, b, 0.0), Err(CanvasError::BadDistance));
        assert_eq!(
            c.calibrate(a, b, f64::INFINITY),
            Err(CanvasError::BadDistance)
        );
    }

    #[test]
    fn records_round_trip_and_bad_ones_are_refused() {
        let mut c = canvas();
        c.calibrate([0.0, 0.0], [100.0, 0.0], 30.0).unwrap();
        c.opacity = 0.8;
        let r = c.to_record();
        assert_eq!(r.kind, CANVAS_KIND);
        assert_eq!(r.blobs, vec![c.image.blob.clone()]);
        assert_eq!(Canvas::from_record(&r).unwrap(), c);
        // Optional fields are left out when unset.
        let plain = Canvas {
            reference: None,
            calibration: None,
            ..canvas()
        };
        let text = plain.to_record().data.to_string();
        assert!(!text.contains("reference") && !text.contains("calibration"));
        assert_eq!(Canvas::from_record(&plain.to_record()).unwrap(), plain);

        let mut newer = r.clone();
        newer.version = 2;
        assert!(Canvas::from_record(&newer).is_err());
        let mut other = r.clone();
        other.kind = "inspect.section".into();
        assert!(Canvas::from_record(&other).is_err());
        let mut no_blob = r.clone();
        no_blob.blobs.clear();
        assert!(Canvas::from_record(&no_blob).is_err());
        let mut bad = c.clone();
        bad.opacity = 1.5;
        assert!(Canvas::from_record(&bad.to_record()).is_err());
        bad.opacity = 0.5;
        bad.mm_per_px = f64::NAN; // written as null
        assert!(Canvas::from_record(&bad.to_record()).is_err());
    }

    #[test]
    fn commands_add_edit_undo_and_delete() {
        let mut doc = Document::new("canvas");
        let c = canvas();
        doc.apply(c.add_command()).unwrap();
        let list = canvases(doc.design());
        assert_eq!(list.len(), 1);
        let key = list[0].0.clone();
        assert_eq!(list[0].1.as_ref().unwrap(), &c);
        let mut half = c.clone();
        half.opacity = 0.25;
        doc.apply(half.command(key.clone())).unwrap();
        assert_eq!(
            Canvas::from_record(doc.design().ext(&key).unwrap())
                .unwrap()
                .opacity,
            0.25
        );
        assert!(doc.undo());
        assert_eq!(
            Canvas::from_record(doc.design().ext(&key).unwrap())
                .unwrap()
                .opacity,
            0.5
        );
        doc.apply(delete_command(key.clone())).unwrap();
        assert!(canvases(doc.design()).is_empty());
        assert_eq!(next_name(doc.design(), "C:/x/photo.png"), "photo");
        assert!(doc.undo());
        assert_eq!(next_name(doc.design(), "photo.jpg"), "photo (2)");
        assert_eq!(next_name(doc.design(), ""), "Canvas");
    }

    #[test]
    fn a_reference_resolves_or_falls_back() {
        let c = canvas();
        let moved = Plane::from_normal(Point3::new(0.0, 0.0, 5.0), Dir3::Z);
        assert_eq!(c.resolved_plane(&|_| Some(moved)), (moved, false));
        assert_eq!(c.resolved_plane(&|_| None), (Plane::XY, true));
        let free = Canvas {
            reference: None,
            ..canvas()
        };
        assert_eq!(free.resolved_plane(&|_| Some(moved)), (Plane::XY, false));
    }
}
