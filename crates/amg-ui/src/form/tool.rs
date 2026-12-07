//! The Form environment's base tool, active while no Form command runs.

use std::borrow::Cow;

use amg_doc::FeatureId;

use super::session::FormLayer;
use super::{FORM_SELECT_CMD, FormDisplay};
use crate::app::CommitBatch;
use crate::command::CmdId;
use crate::input::ViewportEvent;
use crate::select::EntityFilter;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};

/// Keeps the session open and shows its status. Started by the layer (`form.select`), and by
/// the timeline's Edit Feature with the node to open.
///
/// It picks nothing yet: cage elements become selectable with FRM-03. Navigation works as
/// usual (ignored drags go to the navigator).
#[derive(Debug)]
pub struct FormTool {
    id: CmdId,
    edit: Option<FeatureId>,
    display: FormDisplay,
}

impl FormTool {
    /// The tool, opening `init.edit` if it is set.
    pub fn new(init: &ToolInit<'_>) -> FormTool {
        FormTool {
            id: init.command,
            edit: init.edit,
            display: FormDisplay::default(),
        }
    }
}

impl Tool for FormTool {
    fn id(&self) -> CmdId {
        if self.edit.is_some() {
            self.id
        } else {
            FORM_SELECT_CMD
        }
    }

    fn label(&self) -> Cow<'static, str> {
        "Form".into()
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::NONE
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(
            format!(
                "Form · {} display (Ctrl+1/2/3) · Finish Form to leave, Esc to cancel",
                self.display.label()
            )
            .into(),
        )
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        if let Some(id) = self.edit
            && let Some(l) = cx.app().doc_layer::<FormLayer>()
        {
            l.request_open(id);
        }
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        let state = cx
            .app()
            .doc_layer::<FormLayer>()
            .filter(|l| l.is_busy())
            .map(|l| l.display());
        match state {
            Some(d) => self.display = d,
            None => cx.request_finish(FinishReason::Cancel),
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        match ev {
            ViewportEvent::Key {
                key: egui::Key::Escape,
                pressed: true,
                ..
            } => {
                if let Some(l) = cx.app().doc_layer::<FormLayer>() {
                    l.request_cancel();
                }
                cx.app().request_repaint();
                InputResult::Consumed
            }
            // Enter would commit, and so end, the tool.
            ViewportEvent::Key {
                key: egui::Key::Enter,
                ..
            } => InputResult::Consumed,
            _ => InputResult::Ignored,
        }
    }

    fn finish(&mut self, _reason: FinishReason, _cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        None
    }
}
