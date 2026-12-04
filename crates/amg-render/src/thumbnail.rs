//! Headless thumbnails (RND-09, design note §15): the scene from the Home view, fitted, as PNG
//! bytes (DOC-07 `thumbnail.png`, IO-15 3MF thumbnails, `amg-cli`).
//!
//! A thumbnail renders into a temporary view of its own, so the user's views, their cameras
//! and their targets are untouched. It draws the model layer only, without section planes,
//! scene overlays or highlights (all switchable in [`ThumbnailOptions`]).
//!
//! [`Renderer::begin_thumbnail`] only encodes and submits (cheap, safe on the UI thread; the
//! frame falls back to plain shading for pipeline variants still building) and returns a
//! [`PendingThumbnail`] to poll. [`Renderer::thumbnail`] blocks until the PNG is ready, with
//! every variant built first: job, test and headless threads only.

use std::time::Duration;

use amg_core::{Dir3, Point3};

use crate::camera::{Camera, Projection};
use crate::highlight::{HighlightItem, HighlightLayer};
use crate::nav::{DEFAULT_FOV_Y, NavController, StandardView};
use crate::renderer::{Capture, Renderer, RgbaImage, ViewStyle};
use crate::scene::{Layer, LayerMask};
use crate::{RenderError, ViewId};

/// How long [`Renderer::thumbnail`] waits for pipeline variants before rendering with the
/// fallback.
const VARIANT_WAIT: Duration = Duration::from_secs(60);

/// What a thumbnail shows.
#[derive(Clone, Debug)]
pub struct ThumbnailOptions {
    /// Image size, pixels (both non-zero).
    pub size: [u32; 2],
    /// Shading. Default [`ViewStyle::default`] (the viewport's look) without the ground grid.
    pub style: ViewStyle,
    /// Layers drawn and fitted. Default the model layer only.
    pub layers: LayerMask,
    /// View direction. Default [`StandardView::Home`].
    pub view: StandardView,
    /// Lens. Default perspective with a 45° vertical field of view.
    pub projection: Projection,
    /// Apply the scene's section planes. Default false.
    pub sections: bool,
    /// Draw the scene's overlay list (sketches, manipulators). Default false.
    pub overlays: bool,
    /// Keep the hover, selection, error and preview highlights. Default false.
    pub highlights: bool,
}

impl ThumbnailOptions {
    /// The defaults for a `size` image.
    pub fn new(size: [u32; 2]) -> ThumbnailOptions {
        ThumbnailOptions {
            size,
            style: ViewStyle {
                ground_grid: false,
                ..ViewStyle::default()
            },
            layers: LayerMask::only(Layer::Model),
            view: StandardView::Home,
            projection: Projection::Perspective {
                fov_y: DEFAULT_FOV_Y,
            },
            sections: false,
            overlays: false,
            highlights: false,
        }
    }
}

/// A thumbnail in flight ([`Renderer::begin_thumbnail`]).
#[derive(Debug)]
pub struct PendingThumbnail {
    capture: Capture,
}

impl PendingThumbnail {
    /// Non-blocking poll: `Some(png)` once the GPU copy has finished (the PNG encode, about a
    /// millisecond at 256², runs in this call), `None` before and after that.
    pub fn try_get(&mut self) -> Option<Result<Vec<u8>, RenderError>> {
        self.try_get_image()
            .map(|r| r.map(|img| RgbaImage::to_png(&img)))
    }

    /// [`PendingThumbnail::try_get`] without the PNG encode.
    pub fn try_get_image(&mut self) -> Option<Result<RgbaImage, RenderError>> {
        self.capture.try_get()
    }

    /// Blocks until the PNG is ready. Job and test threads only.
    ///
    /// # Errors
    /// [`RenderError::Gpu`] on device loss or a failed map.
    pub fn wait(self) -> Result<Vec<u8>, RenderError> {
        Ok(self.wait_image()?.to_png())
    }

    /// [`PendingThumbnail::wait`] without the PNG encode.
    ///
    /// # Errors
    /// As [`PendingThumbnail::wait`].
    pub fn wait_image(self) -> Result<RgbaImage, RenderError> {
        self.capture.wait()
    }
}

impl Renderer {
    /// The camera of a thumbnail: `opts.view` with `opts.projection`, fitted to the visible
    /// instances in `opts.layers` the way the viewport's Home / fit does (bounding sphere over
    /// about 95 % of the smaller image dimension). An empty scene keeps a default distance.
    pub fn thumbnail_camera(&self, opts: &ThumbnailOptions) -> Camera {
        let bounds = self.scene().visible_bounds_in(opts.layers);
        let mut cam = Camera {
            eye: Point3::new(0.0, -200.0, 100.0),
            target: Point3::ZERO,
            up: Dir3::Z,
            projection: opts.projection,
        };
        NavController::new().set_view(&mut cam, opts.view, bounds, opts.size, false);
        cam
    }

    /// Starts a thumbnail: renders it into a temporary view, submits, and starts the read-back.
    /// Never blocks; pipeline variants that are still building fall back to plain shading (use
    /// [`Renderer::thumbnail_with`] off the UI thread for an exact image).
    ///
    /// # Errors
    /// [`RenderError::InvalidData`] for a zero or over-limit size, [`RenderError::Gpu`] on
    /// device loss.
    pub fn begin_thumbnail(
        &mut self,
        opts: &ThumbnailOptions,
    ) -> Result<PendingThumbnail, RenderError> {
        self.start_thumbnail(opts, false)
    }

    /// A PNG thumbnail of the scene from the Home view, fitted, at `size` with the default
    /// [`ThumbnailOptions`]. Blocks (pipeline variants, GPU, read-back, encode): job, test and
    /// headless threads only.
    ///
    /// # Errors
    /// As [`Renderer::begin_thumbnail`].
    pub fn thumbnail(&mut self, size: [u32; 2]) -> Result<Vec<u8>, RenderError> {
        self.thumbnail_with(&ThumbnailOptions::new(size))
    }

    /// [`Renderer::thumbnail`] with explicit options.
    ///
    /// # Errors
    /// As [`Renderer::begin_thumbnail`].
    pub fn thumbnail_with(&mut self, opts: &ThumbnailOptions) -> Result<Vec<u8>, RenderError> {
        self.start_thumbnail(opts, true)?.wait()
    }

    fn start_thumbnail(
        &mut self,
        opts: &ThumbnailOptions,
        wait_variants: bool,
    ) -> Result<PendingThumbnail, RenderError> {
        let max = self.gpu().device().limits().max_texture_dimension_2d;
        if opts.size.iter().any(|&d| d == 0 || d > max) {
            return Err(RenderError::InvalidData(format!(
                "thumbnail size {}x{} must be within 1..={max}",
                opts.size[0], opts.size[1]
            )));
        }
        let camera = self.thumbnail_camera(opts);
        let id = self.create_view(opts.size);
        if let Some(v) = self.view_mut(id) {
            v.camera = camera;
            v.style = opts.style;
            v.layers = opts.layers;
            v.sections_enabled = opts.sections;
            v.scene_overlays = opts.overlays;
            v.show_view_cube = false;
        }
        if wait_variants {
            self.request_view_variants(id);
            self.wait_for_variants(VARIANT_WAIT);
        }
        let result = self.capture_without_highlights(id, !opts.highlights);
        self.remove_view(id);
        Ok(PendingThumbnail { capture: result? })
    }

    /// Captures `id`, with the highlight layers emptied for this frame when `clear` is set
    /// (restored before returning, so the next viewport frame shows them again).
    fn capture_without_highlights(
        &mut self,
        id: ViewId,
        clear: bool,
    ) -> Result<Capture, RenderError> {
        let saved: Option<Vec<Vec<HighlightItem>>> = clear
            .then(|| {
                HighlightLayer::ALL
                    .iter()
                    .map(|&l| self.scene().highlight_layer(l).to_vec())
                    .collect::<Vec<_>>()
            })
            .filter(|layers| layers.iter().any(|l| !l.is_empty()));
        if saved.is_some() {
            for l in HighlightLayer::ALL {
                self.scene_mut().set_highlight_layer(l, &[]);
            }
        }
        let result = self.capture(id);
        if let Some(saved) = saved {
            for (l, items) in HighlightLayer::ALL.into_iter().zip(saved) {
                self.scene_mut().set_highlight_layer(l, &items);
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_draw_the_model_from_home_without_extras() {
        let o = ThumbnailOptions::new([256, 256]);
        assert_eq!(o.view, StandardView::Home);
        assert!(o.layers.contains(Layer::Model));
        assert!(!o.layers.contains(Layer::Preview));
        assert!(!o.layers.contains(Layer::Ghost));
        assert!(!o.style.ground_grid);
        assert!(!o.sections && !o.overlays && !o.highlights);
        assert!(
            matches!(o.projection, Projection::Perspective { fov_y } if (fov_y - DEFAULT_FOV_Y).abs() < 1e-15)
        );
    }
}
