//! Appearance colours in the viewport (MAT-03): every body with an appearance (its own, or
//! the default appearance of its material) is drawn in the appearance's base colour, so an
//! assigned material shows at once. View state: nothing is saved or put on the undo stack.
//!
//! A per-document [`DocLayer`] sets [`LayerOut::body_tints`] (the INS-10 hook) unless an
//! earlier layer set it already: "Display Component Colours" (INS-10) wins while it is on, and
//! a workspace's own body views (AM-11) override both. The colours are rebuilt only when the
//! document changed (history revision or a new evaluated state), and the same `Arc` is handed
//! out otherwise, so the scene adapter sees no change and uploads nothing.

use std::sync::Arc;

use amg_doc::{Design, Revision};

use crate::app::AppCx;
use crate::layer::{DocLayer, LayerOut};
use crate::scene::BodyTints;

/// The layer id.
pub const TINT_LAYER: &str = "materials.appearance_colors";

/// The base colours (linear RGB) of the bodies of `design` that have an appearance.
pub fn body_tints(design: &Design) -> BodyTints {
    design
        .explicit_body_props()
        .filter_map(|(body, _)| {
            let a = design.body_appearance(body)?;
            let [r, g, b, _] = a.base_color.to_linear_f32();
            Some((body, [r, g, b]))
        })
        .collect()
}

/// The appearance-colour layer of one document.
#[derive(Debug, Default)]
pub struct TintLayer {
    /// (history revision, design revision, evaluated state) the colours were built for: the
    /// evaluated state also changes when a document is replaced in its tab.
    built_for: Option<(Revision, Revision, usize)>,
    tints: Option<Arc<BodyTints>>,
    rebuilds: u64,
}

impl TintLayer {
    /// How often the colours were rebuilt (tests: only on document changes).
    pub fn rebuilds(&self) -> u64 {
        self.rebuilds
    }

    /// The colours in force (`None`: no body has an appearance).
    pub fn tints(&self) -> Option<&Arc<BodyTints>> {
        self.tints.as_ref()
    }
}

/// Creates the layer (`DocLayerDef::create`).
pub fn create_layer() -> Box<dyn DocLayer> {
    Box::new(TintLayer::default())
}

impl DocLayer for TintLayer {
    fn update(&mut self, cx: &mut AppCx<'_>, out: &mut LayerOut<'_>) {
        let doc = &cx.doc_tab().document;
        let key = (
            doc.history().revision(),
            doc.design().revision(),
            Arc::as_ptr(doc.evaluated()).addr(),
        );
        if self.built_for != Some(key) {
            self.built_for = Some(key);
            self.rebuilds += 1;
            let tints = body_tints(doc.design());
            self.tints = (!tints.is_empty()).then(|| Arc::new(tints));
        }
        if out.body_tints.is_none()
            && let Some(t) = &self.tints
        {
            *out.body_tints = Some(Arc::clone(t));
        }
    }
}
