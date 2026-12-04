//! Drag and drop of materials (MAT-03): the payload a browser row carries, the browser-tree
//! drop target, and the viewport drop.
//!
//! - A material row of the browser panel puts a [`MaterialDrag`] into
//!   [`egui::DragAndDrop`] when a drag starts.
//! - **Browser tree:** [`MaterialDropProvider`] accepts the payload over any body row (mesh or
//!   solid) through the UI-07 drop hook; the row is outlined and the body highlighted, and the
//!   release assigns the material to that body.
//! - **Viewport:** while the payload is held over the viewport, the router's hover pick runs as
//!   usual and highlights the body under the pointer; the panel takes the payload on release
//!   and assigns it to that body ([`viewport_drop`]).
//!
//! Each drop is one [`CommitBatch`](crate::CommitBatch), so one undo step.

use std::sync::Arc;

use amg_doc::BodyId;
use amg_materials::{LibrarySet, Material};

use crate::app::{AppCx, CmdEnv};
use crate::browser::{BrowserAnchor, BrowserNode, BrowserProvider};

/// What a dragged material row carries.
#[derive(Clone, Debug)]
pub struct MaterialDrag {
    /// The material (a library entry or the design's own copy).
    pub material: Arc<Material>,
    /// The libraries it came from (default appearance lookup).
    pub libs: Arc<LibrarySet>,
}

/// Assigns the payload's material to `body` (one undo step). Returns true if anything changed.
pub fn assign_drop(cx: &mut AppCx<'_>, drag: &MaterialDrag, body: BodyId) -> bool {
    let batch = super::assign_batch(cx.env().design, &drag.libs, &[body], &drag.material);
    match batch {
        Some(b) => {
            cx.submit(b);
            true
        }
        None => false,
    }
}

/// The body a drop over the viewport lands on: the hover pick under the pointer, if it is (a
/// part of) a body.
pub fn viewport_target(env: &CmdEnv<'_>) -> Option<BodyId> {
    env.hovered.and_then(|h| h.target.body())
}

/// The viewport half of a drop, called by the panel once per frame: if a [`MaterialDrag`] is
/// released this frame outside `panel_rect` over a body in the viewport, takes the payload and
/// assigns it. Returns the body it was assigned to.
pub fn viewport_drop(
    ctx: &egui::Context,
    panel_rect: egui::Rect,
    cx: &mut AppCx<'_>,
) -> Option<BodyId> {
    let released = ctx.input(|i| i.pointer.any_released());
    if !released || !egui::DragAndDrop::has_payload_of_type::<MaterialDrag>(ctx) {
        return None;
    }
    let pos = ctx.input(|i| i.pointer.latest_pos())?;
    if panel_rect.contains(pos) {
        return None;
    }
    let body = viewport_target(&cx.env())?;
    let drag = egui::DragAndDrop::take_payload::<MaterialDrag>(ctx)?;
    assign_drop(cx, &drag, body);
    Some(body)
}

/// The browser-tree drop target (a browser provider with no nodes of its own).
#[derive(Debug)]
pub struct MaterialDropProvider;

fn node_body(node: &BrowserNode) -> Option<BodyId> {
    node.target.as_ref().and_then(|t| t.target.body())
}

impl BrowserProvider for MaterialDropProvider {
    fn id(&self) -> &'static str {
        "materials"
    }

    fn affected_by(&self, _ev: &amg_doc::DocEvent) -> bool {
        false
    }

    fn build(&self, _env: &CmdEnv<'_>, _anchor: &BrowserAnchor, _out: &mut Vec<BrowserNode>) {}

    fn accepts_drop(&self, ctx: &egui::Context, _env: &CmdEnv<'_>, node: &BrowserNode) -> bool {
        egui::DragAndDrop::has_payload_of_type::<MaterialDrag>(ctx) && node_body(node).is_some()
    }

    fn on_drop(&self, ctx: &egui::Context, node: &BrowserNode, cx: &mut AppCx<'_>) {
        let Some(body) = node_body(node) else {
            return;
        };
        if let Some(drag) = egui::DragAndDrop::take_payload::<MaterialDrag>(ctx) {
            assign_drop(cx, &drag, body);
        }
    }
}
