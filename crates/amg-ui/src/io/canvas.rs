//! Canvases in the viewport and the browser (S12 §11, IO-10): Fusion's Insert ▸ Canvas.
//!
//! - **Records.** A canvas is an `io.canvas` extension record
//!   ([`amg_features::io::canvas::Canvas`]); create, edit, calibrate, hide, rename and delete are
//!   `Command::AddExt` / `SetExt`, one undo step each, saved with the design. The picture file is
//!   a blob of the record, kept in the document's blob store ([`AppCx::add_blob`]).
//! - **Pictures.** [`CanvasLayer`] decodes each picture once per document on a job
//!   ([`PICTURE_JOB`]: PNG/JPEG decode, a display copy of at most [`DISPLAY_MAX_SIDE`] pixels,
//!   the GPU upload), and draws every visible canvas as an RND-07 image plane through
//!   [`LayerOut::image_planes`]. While a picture is still loading, or cannot be read, the canvas
//!   shows as a dashed outline. Nothing heavy runs on the UI thread.
//! - **Planes.** A canvas on an origin or construction plane follows it (resolved every frame);
//!   a canvas on a planar face keeps the face's plane as it was when the canvas was placed.
//! - **Browser.** A "Canvases" folder at the root lists the canvases with their eye; the row
//!   menu has Edit Canvas, Calibrate and Delete; a double click edits.
//!
//! The dialogs are [`super::canvas_tool::CanvasTool`] (insert / edit) and
//! [`super::canvas_tool::CalibrateTool`].

use std::collections::HashMap;
use std::sync::Arc;

use amg_core::{Plane, Point3};
use amg_doc::{BlobRef, DocEvent, EntityRef, ExtKey};
use amg_features::inspect::doc::base::is_construction;
use amg_features::io::canvas::{CANVAS_KIND, Canvas, canvases, delete_command};
use amg_io::raster::{RasterError, RasterFormat, RasterLimits, decode_raster, downscale};
use amg_jobs::{JobCtx, JobError, JobHandle, SpawnOptions};
use amg_render::{DepthMode, LineStyle, RenderError, RgbaImage};

use crate::app::{AppCx, CmdEnv, CommitBatch};
use crate::browser::{BrowserAnchor, BrowserNode, BrowserProvider, NodeKey};
use crate::command::{CmdId, Enablement};
use crate::layer::{DocLayer, DocLayerDef, LayerOut};
use crate::scene::{ImagePlane, ImageUpload, MeshUploader};

/// Insert ▸ Canvas… (starts [`super::canvas_tool::CanvasTool`]).
pub const CANVAS_CMD: CmdId = CmdId("io.canvas");
/// Calibrate Canvas (starts [`super::canvas_tool::CalibrateTool`]).
pub const CALIBRATE_CMD: CmdId = CmdId("io.canvas_calibrate");
/// Id of the document layer.
pub const CANVAS_LAYER: &str = "io.canvas";
/// The browser folder of the canvases.
pub const CANVAS_FOLDER: NodeKey = NodeKey::new("io.canvases");
/// Label of the job that decodes and uploads a picture (jobs panel).
pub const PICTURE_JOB: &str = "Canvas picture";
/// Longer side of the display copy of a picture, pixels (the record keeps the full size).
pub const DISPLAY_MAX_SIDE: u32 = 4096;
/// Prefix of a canvas row's key (`io.canvas/<ext id>`).
const ROW_PREFIX: &str = "io.canvas/";

/// Colour of a canvas outline (loading, failed, being edited), linear RGBA.
const OUTLINE: [f32; 4] = [0.25, 0.5, 0.95, 0.9];

/// The browser row key of the canvas under `key`.
pub fn row_key(key: &ExtKey) -> NodeKey {
    NodeKey::owned(format!("{ROW_PREFIX}{}", key.id))
}

/// The record key of a canvas row.
pub fn key_of_row(node: &NodeKey) -> Option<ExtKey> {
    let id = node.as_str().strip_prefix(ROW_PREFIX)?.parse().ok()?;
    Some(ExtKey {
        kind: CANVAS_KIND.to_owned(),
        id,
    })
}

// ---- pictures -------------------------------------------------------------------------------

/// Why a picture cannot be shown.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum PictureError {
    /// The file cannot be read.
    #[error("cannot read {path}: {source}")]
    Read {
        /// The file.
        path: std::path::PathBuf,
        /// Cause.
        #[source]
        source: std::io::Error,
    },
    /// Not a PNG / JPEG, damaged, or too large.
    #[error(transparent)]
    Raster(#[from] RasterError),
    /// The GPU upload failed.
    #[error("the picture cannot be uploaded: {0}")]
    Upload(String),
    /// Cancelled.
    #[error("cancelled")]
    Cancelled,
}

impl From<amg_core::Cancelled> for PictureError {
    fn from(_: amg_core::Cancelled) -> Self {
        PictureError::Cancelled
    }
}

impl amg_core::Diagnostic for PictureError {
    fn user_message(&self) -> String {
        match self {
            PictureError::Read { path, .. } => format!("Cannot read {}.", path.display()),
            PictureError::Raster(e) => e.user_message(),
            PictureError::Upload(m) => format!("The picture cannot be shown: {m}."),
            PictureError::Cancelled => "Cancelled.".into(),
        }
    }

    fn hint(&self) -> Option<String> {
        match self {
            PictureError::Read { .. } => {
                Some("Check that the file exists and that you may read it.".into())
            }
            PictureError::Raster(e) => e.hint(),
            PictureError::Upload(_) => Some("Use a smaller picture.".into()),
            PictureError::Cancelled => None,
        }
    }

    fn severity(&self) -> amg_core::Severity {
        match self {
            PictureError::Cancelled => amg_core::Severity::Info,
            _ => amg_core::Severity::Error,
        }
    }

    fn is_cancelled(&self) -> bool {
        matches!(self, PictureError::Cancelled)
    }
}

/// A decoded and uploaded picture.
#[derive(Clone, Debug)]
pub struct Prepared {
    /// PNG or JPEG.
    pub format: RasterFormat,
    /// Full width, pixels (after the EXIF orientation).
    pub width: u32,
    /// Full height, pixels.
    pub height: u32,
    /// The resolution the file states, pixels per inch.
    pub dpi: Option<f64>,
    /// The display copy on the GPU (or its size, without one).
    pub upload: Arc<ImageUpload>,
}

/// Decodes `bytes`, makes the display copy and uploads it. Job threads.
///
/// # Errors
/// [`PictureError::Raster`], [`PictureError::Upload`] or [`PictureError::Cancelled`].
pub fn prepare_picture(
    bytes: &[u8],
    uploader: &dyn MeshUploader,
    ctx: &JobCtx,
) -> Result<Prepared, PictureError> {
    let full = decode_raster(bytes, &RasterLimits::default(), ctx)?;
    ctx.checkpoint()?;
    let shown = downscale(&full, DISPLAY_MAX_SIDE);
    ctx.checkpoint()?;
    let (width, height, format, dpi) = (full.width, full.height, full.format, full.dpi);
    let display = shown.unwrap_or(full);
    let img = RgbaImage {
        size: [display.width, display.height],
        pixels: display.rgba,
    };
    let up = uploader
        .upload_image(&img)
        .map_err(|e: RenderError| PictureError::Upload(e.to_string()))?;
    Ok(Prepared {
        format,
        width,
        height,
        dpi,
        upload: Arc::new(ImageUpload::new(up)),
    })
}

/// Where a canvas's picture is.
#[derive(Clone, Debug, PartialEq)]
pub enum PictureState {
    /// Being decoded.
    Loading,
    /// Shown; the display copy's size.
    Ready([u32; 2]),
    /// Cannot be shown (the message).
    Failed(String),
}

enum Picture {
    Loading(JobHandle<Prepared, PictureError>),
    Ready(Arc<ImageUpload>),
    Failed(String),
}

impl Picture {
    fn state(&self) -> PictureState {
        match self {
            Picture::Loading(_) => PictureState::Loading,
            Picture::Ready(u) => PictureState::Ready(u.size()),
            Picture::Failed(m) => PictureState::Failed(m.clone()),
        }
    }
}

// ---- layer ----------------------------------------------------------------------------------

/// A dialog's draft, shown instead of (or in addition to) the records.
#[derive(Clone, Debug, PartialEq)]
pub struct Preview {
    /// The record it replaces; `None` for a new canvas.
    pub key: Option<ExtKey>,
    /// The draft.
    pub canvas: Canvas,
}

/// One canvas as the view shows it this frame.
#[derive(Clone, Debug, PartialEq)]
pub struct ShownCanvas {
    /// Its record (`None`: the dialog's new canvas).
    pub key: Option<ExtKey>,
    /// The canvas (the draft for the one being edited).
    pub canvas: Canvas,
    /// The plane it lies on now.
    pub plane: Plane,
    /// The picture's corners: top-left, top-right, bottom-right, bottom-left.
    pub corners: [Point3; 4],
    /// The picture.
    pub picture: PictureState,
}

/// The per-document canvas state: picture cache, the dialog's draft, the frame's canvases.
#[derive(Default)]
pub struct CanvasLayer {
    pictures: HashMap<BlobRef, Picture>,
    preview: Option<Preview>,
    edit: Option<ExtKey>,
    calibrate: Option<ExtKey>,
    shown: Vec<ShownCanvas>,
    bad: Vec<(ExtKey, String)>,
}

impl std::fmt::Debug for CanvasLayer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CanvasLayer")
            .field("pictures", &self.pictures.len())
            .field("shown", &self.shown.len())
            .finish_non_exhaustive()
    }
}

fn create_layer() -> Box<dyn DocLayer> {
    Box::new(CanvasLayer::default())
}

/// The plane of `c` now: an origin or construction plane is resolved, a face keeps its plane.
pub fn plane_of(env: &CmdEnv<'_>, c: &Canvas) -> Plane {
    c.resolved_plane(&|e: &EntityRef| {
        if is_construction(e) {
            crate::construct::base_plane(env.design, env.evaluated, e)
        } else {
            None
        }
    })
    .0
}

impl CanvasLayer {
    /// Shows `p` instead of its record (or as a new canvas); `None` ends the preview.
    pub fn set_preview(&mut self, p: Option<Preview>) {
        self.preview = p;
    }

    /// Asks the next Canvas tool to edit the record under `key`.
    pub fn request_edit(&mut self, key: ExtKey) {
        self.edit = Some(key);
    }

    /// The pending edit request (taken by the tool).
    pub fn take_edit(&mut self) -> Option<ExtKey> {
        self.edit.take()
    }

    /// Asks the next Calibrate tool to calibrate the record under `key`.
    pub fn request_calibrate(&mut self, key: ExtKey) {
        self.calibrate = Some(key);
    }

    /// The pending calibrate request (taken by the tool).
    pub fn take_calibrate(&mut self) -> Option<ExtKey> {
        self.calibrate.take()
    }

    /// Hands over a picture the insert dialog already decoded and uploaded.
    pub fn provide_picture(&mut self, blob: BlobRef, upload: Arc<ImageUpload>) {
        self.pictures.insert(blob, Picture::Ready(upload));
    }

    /// The canvases the view shows this frame (records in key order, then a new draft).
    pub fn shown(&self) -> &[ShownCanvas] {
        &self.shown
    }

    /// Records that cannot be read, with the reason.
    pub fn bad_records(&self) -> &[(ExtKey, String)] {
        &self.bad
    }

    /// The picture of `blob`, if the layer knows it.
    pub fn picture(&self, blob: &BlobRef) -> Option<PictureState> {
        self.pictures.get(blob).map(Picture::state)
    }

    /// Starts the job of `blob` (the payload comes from the document's blob store).
    fn load(&mut self, cx: &mut AppCx<'_>, blob: &BlobRef, uploader: &Arc<dyn MeshUploader>) {
        let Some(bytes) = cx.blob(blob) else {
            self.pictures.insert(
                blob.clone(),
                Picture::Failed("the picture is missing from the design".into()),
            );
            return;
        };
        let uploader = Arc::clone(uploader);
        let h = cx
            .jobs()
            .spawn_fn(PICTURE_JOB, SpawnOptions::default(), move |ctx: &JobCtx| {
                prepare_picture(&bytes, uploader.as_ref(), ctx)
            });
        self.pictures.insert(blob.clone(), Picture::Loading(h));
    }

    fn poll(&mut self, cx: &mut AppCx<'_>) {
        let mut busy = false;
        for p in self.pictures.values_mut() {
            let Picture::Loading(h) = p else { continue };
            let Some(r) = h.try_take() else {
                busy = true;
                continue;
            };
            *p = match r {
                Ok(prep) => Picture::Ready(prep.upload),
                Err(JobError::Failed(e)) => Picture::Failed(amg_core::Diagnostic::user_message(&e)),
                Err(e) => Picture::Failed(e.to_string()),
            };
            cx.request_repaint();
        }
        if busy {
            cx.request_repaint_after(std::time::Duration::from_millis(30));
        }
    }

    fn update_inner(&mut self, cx: &mut AppCx<'_>, out: &mut LayerOut<'_>) {
        let uploader = out.scene.uploader();
        self.poll(cx);
        let mut list: Vec<(Option<ExtKey>, Canvas)> = Vec::new();
        self.bad.clear();
        {
            let env = cx.env();
            for (key, r) in canvases(env.design) {
                match r {
                    Ok(c) => list.push((Some(key), c)),
                    Err(e) => self.bad.push((key, e.to_string())),
                }
            }
        }
        if let Some(p) = &self.preview {
            match list
                .iter_mut()
                .find(|(k, _)| p.key.is_some() && *k == p.key)
            {
                Some(slot) => slot.1 = p.canvas.clone(),
                None => list.push((None, p.canvas.clone())),
            }
        }
        // Drop the pictures nothing shows any more (undo decodes them again from the store).
        self.pictures
            .retain(|b, _| list.iter().any(|(_, c)| c.image.blob == *b));
        let mut shown = Vec::with_capacity(list.len());
        for (key, c) in list {
            if !self.pictures.contains_key(&c.image.blob) {
                self.load(cx, &c.image.blob, &uploader);
            }
            let plane = plane_of(&cx.env(), &c);
            let corners = c.corners(&plane);
            let picture = self
                .pictures
                .get(&c.image.blob)
                .map_or(PictureState::Loading, Picture::state);
            let editing = self.preview.as_ref().is_some_and(|p| p.key == key);
            if c.visible || editing {
                if let Some(Picture::Ready(up)) = self.pictures.get(&c.image.blob) {
                    out.image_planes.push(ImagePlane {
                        upload: Arc::clone(up),
                        corners,
                        opacity: c.opacity as f32,
                    });
                }
                if editing || !matches!(picture, PictureState::Ready(_)) {
                    let mut ring = corners.to_vec();
                    ring.push(corners[0]);
                    out.overlays.polyline(
                        &ring,
                        LineStyle {
                            width_px: 1.5,
                            color: OUTLINE,
                            dash: Some((6.0, 4.0)),
                            depth: DepthMode::Test,
                        },
                        None,
                    );
                }
            }
            shown.push(ShownCanvas {
                key,
                canvas: c,
                plane,
                corners,
                picture,
            });
        }
        self.shown = shown;
    }
}

impl DocLayer for CanvasLayer {
    fn update(&mut self, cx: &mut AppCx<'_>, out: &mut LayerOut<'_>) {
        self.update_inner(cx, out);
    }
}

// ---- commands on records ----------------------------------------------------------------------

fn record(env: &CmdEnv<'_>, key: &ExtKey) -> Option<Canvas> {
    Canvas::from_record(env.design.ext(key)?).ok()
}

/// Calibrate is enabled while the design has a canvas.
pub(crate) fn has_canvas(env: &CmdEnv<'_>) -> Enablement {
    if canvases(env.design).iter().any(|(_, r)| r.is_ok()) {
        Enablement::Enabled
    } else {
        Enablement::disabled("Insert a canvas first")
    }
}

/// Opens the Canvas dialog on the record under `key`.
pub fn edit(cx: &mut AppCx<'_>, key: ExtKey) {
    if let Some(l) = cx.doc_layer::<CanvasLayer>() {
        l.request_edit(key);
        cx.start_tool(CANVAS_CMD);
    }
}

/// Starts calibrating the canvas under `key`.
pub fn calibrate(cx: &mut AppCx<'_>, key: ExtKey) {
    if let Some(l) = cx.doc_layer::<CanvasLayer>() {
        l.request_calibrate(key);
        cx.start_tool(CALIBRATE_CMD);
    }
}

/// Deletes the canvas under `key` (one undo step).
pub fn delete(cx: &mut AppCx<'_>, key: ExtKey) {
    cx.submit(CommitBatch {
        label: "Delete Canvas".to_owned(),
        commands: vec![delete_command(key)],
    });
}

/// Replaces the canvas under `key` (one undo step labelled `label`).
pub fn submit_set(cx: &mut AppCx<'_>, label: &str, key: ExtKey, canvas: &Canvas) {
    cx.submit(CommitBatch {
        label: label.to_owned(),
        commands: vec![canvas.command(key)],
    });
}

/// Shows or hides the canvas under `key` (one undo step).
pub fn set_visible(cx: &mut AppCx<'_>, key: ExtKey, visible: bool) {
    let Some(mut c) = record(&cx.env(), &key) else {
        return;
    };
    if c.visible == visible {
        return;
    }
    c.visible = visible;
    let label = if visible {
        "Show Canvas"
    } else {
        "Hide Canvas"
    };
    submit_set(cx, label, key, &c);
}

/// Renames the canvas under `key` (one undo step).
pub fn rename(cx: &mut AppCx<'_>, key: ExtKey, name: &str) {
    let Some(mut c) = record(&cx.env(), &key) else {
        return;
    };
    let name = name.trim();
    if name.is_empty() || c.name == name {
        return;
    }
    name.clone_into(&mut c.name);
    submit_set(cx, "Rename Canvas", key, &c);
}

// ---- browser ----------------------------------------------------------------------------------

/// The "Canvases" folder at the browser root: one row per canvas with its eye.
#[derive(Debug)]
struct CanvasNodes;

impl BrowserProvider for CanvasNodes {
    fn id(&self) -> &'static str {
        "io.canvas"
    }

    fn affected_by(&self, ev: &DocEvent) -> bool {
        matches!(ev, DocEvent::ExtChanged(k) if k.kind == CANVAS_KIND)
    }

    fn build(&self, env: &CmdEnv<'_>, anchor: &BrowserAnchor, out: &mut Vec<BrowserNode>) {
        if *anchor != BrowserAnchor::Root {
            return;
        }
        let rows: Vec<BrowserNode> = canvases(env.design)
            .into_iter()
            .map(|(k, r)| match r {
                Ok(c) => BrowserNode::new(row_key(&k), c.name)
                    .icon(crate::icons::cmd::IO_CANVAS)
                    .visible(c.visible)
                    .renamable(),
                Err(_) => BrowserNode::new(row_key(&k), format!("Canvas {} (unreadable)", k.id))
                    .badge(Some(amg_core::Severity::Error)),
            })
            .collect();
        if rows.is_empty() {
            return;
        }
        out.push(
            BrowserNode::new(CANVAS_FOLDER, "Canvases")
                .icon(crate::icons::cmd::IO_CANVAS)
                .children(rows),
        );
    }

    fn set_visible(&self, node: &NodeKey, visible: bool, cx: &mut AppCx<'_>) {
        if let Some(k) = key_of_row(node) {
            set_visible(cx, k, visible);
        }
    }

    fn rename(&self, node: &NodeKey, name: &str, cx: &mut AppCx<'_>) {
        if let Some(k) = key_of_row(node) {
            rename(cx, k, name);
        }
    }

    fn double_click(&self, node: &NodeKey, cx: &mut AppCx<'_>) {
        if let Some(k) = key_of_row(node) {
            edit(cx, k);
        }
    }

    fn context_menu(&self, node: &NodeKey, ui: &mut egui::Ui, cx: &mut AppCx<'_>) {
        let Some(k) = key_of_row(node) else {
            return;
        };
        if ui.button("Edit Canvas").clicked() {
            edit(cx, k.clone());
            ui.close();
        }
        if ui.button("Calibrate").clicked() {
            calibrate(cx, k.clone());
            ui.close();
        }
        if ui.button("Delete").clicked() {
            delete(cx, k);
            ui.close();
        }
    }
}

/// Registers the layer and the browser folder (commands: `io::register`).
pub(crate) fn register(r: &mut crate::module::Registrar<'_>) {
    r.doc_layer(DocLayerDef {
        id: CANVAS_LAYER,
        create: create_layer,
    });
    r.browser_provider(Box::new(CanvasNodes));
}

#[cfg(test)]
mod tests {
    #![allow(clippy::unwrap_used, reason = "tests")]

    use super::*;

    #[test]
    fn row_keys_round_trip() {
        let k = ExtKey {
            kind: CANVAS_KIND.to_owned(),
            id: 7,
        };
        assert_eq!(key_of_row(&row_key(&k)), Some(k));
        assert_eq!(key_of_row(&NodeKey::new("inspect.section/7")), None);
    }

    #[test]
    fn prepare_makes_a_bounded_display_copy() {
        let img = image_png(5000, 10);
        let up = crate::scene::CpuSceneBackend::new();
        let uploader = crate::scene::SceneBackend::uploader(&up);
        let p = prepare_picture(&img, uploader.as_ref(), &JobCtx::detached()).unwrap();
        assert_eq!((p.width, p.height, p.format), (5000, 10, RasterFormat::Png));
        assert_eq!(p.upload.size(), [DISPLAY_MAX_SIDE, 8]);
        assert!(matches!(
            prepare_picture(b"nope", uploader.as_ref(), &JobCtx::detached()),
            Err(PictureError::Raster(RasterError::UnknownFormat))
        ));
    }

    /// A grey PNG of `w` × `h`.
    fn image_png(w: u32, h: u32) -> Vec<u8> {
        let img = image::GrayImage::from_pixel(w, h, image::Luma([128]));
        let mut out = Vec::new();
        img.write_to(&mut std::io::Cursor::new(&mut out), image::ImageFormat::Png)
            .unwrap();
        out
    }
}
