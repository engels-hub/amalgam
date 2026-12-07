//! The Form session: [`FormLayer`] (a per-document view layer) owns the open [`FormSession`].
//!
//! **Entering.** Create Form adds a `form.create` node at the marker and opens it. Editing an
//! existing node rolls the timeline back to just after it (one undo entry, "Edit Form"), so the
//! viewport shows the form and nothing downstream recomputes while its cage changes.
//!
//! **Leaving.** [`FormLayer::request_finish`] commits one undo entry "Finish Form": the
//! `form.convert` node the [`FinishOutput`](super::FinishOutput) preference asks for, if the
//! form has none, and the marker back where it was. [`FormLayer::request_cancel`] (Esc) undoes
//! the entry while nothing else has changed; after an edit it keeps the form open and says so.
//!
//! The session also ends when the document leaves it: the node was deleted or suppressed, its
//! creation or the rollback was undone, or the marker was moved before the node.
//!
//! **Saving** while the timeline is rolled back writes the marker Finish Form would restore.

use std::cell::Cell;
use std::rc::Rc;
use std::sync::Arc;

use amg_core::Transform;
use amg_doc::{
    BodyGeom, BodyId, Command, Design, DesignMode, DesignSnapshot, FeatureBox, FeatureId, Revision,
    Timeline,
};
use amg_features::form::{FormConvertFeature, FormFeature};
use amg_features::mesh::OutputMode;
use amg_render::OverlayList;
use amg_subd::convert::BrepOpts;
use amg_subd::{SubdCage, SubdOptions};

use super::display::{CageTessellator, control_frame};
use super::{FORM_CONTEXT, FORM_SELECT_CMD, FinishOutput, FormDisplay};
use crate::app::{AppCx, CommitBatch};
use crate::design::{DESIGN, SKETCH_CONTEXT};
use crate::layer::{DocLayer, DocLayerDef, LayerOut};
use crate::notify::Notification;
use crate::scene::{BodyTessellator, BodyTessellators, SceneAdapter};

/// The layer registration.
pub const FORM_LAYER: DocLayerDef = DocLayerDef {
    id: "form.session",
    create: || Box::new(FormLayer::default()),
};

/// Edge length of the starter box, mm.
const STARTER_SIZE: f64 = 20.0;

/// The cage a new form starts with: a box with 2 × 2 faces per side, centred on the origin.
///
/// `form.create` refuses a cage without faces, so a new node cannot be empty. FRM-02's
/// primitives replace this.
pub fn starter_cage() -> Result<SubdCage, amg_subd::SubdError> {
    let mut lattice: Vec<[u32; 3]> = Vec::new();
    let mut faces = Vec::new();
    for axis in 0..3 {
        for side in [0, 2] {
            // Counter-clockwise seen from outside.
            let (u, w) = if side == 2 {
                ((axis + 1) % 3, (axis + 2) % 3)
            } else {
                ((axis + 2) % 3, (axis + 1) % 3)
            };
            for (a, b) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let face = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(da, db)| {
                    let mut c = [side; 3];
                    c[u] = a + da;
                    c[w] = b + db;
                    let i = lattice.iter().position(|l| *l == c).unwrap_or_else(|| {
                        lattice.push(c);
                        lattice.len() - 1
                    });
                    // At most 26 lattice points.
                    i as u32
                });
                faces.push(face.to_vec());
            }
        }
    }
    let positions: Vec<amg_core::Point3> = lattice
        .iter()
        .map(|c| {
            let at = |i: usize| (f64::from(c[i]) - 1.0) * STARTER_SIZE / 2.0;
            amg_core::Point3::new(at(0), at(1), at(2))
        })
        .collect();
    SubdCage::from_polygons(
        &positions,
        &faces,
        SubdOptions::default(),
        &amg_core::Tolerance::DEFAULT,
    )
}

/// Where Finish Form puts the marker back after a rollback.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Resume {
    /// The end of the timeline.
    End,
    /// Just before this node.
    Before(FeatureId),
}

impl Resume {
    /// The marker index in `t`; the end if the node is gone.
    fn index(self, t: &Timeline) -> usize {
        match self {
            Resume::End => t.len(),
            Resume::Before(id) => t.node(id).map_or(t.len(), |(i, _)| i),
        }
    }
}

/// An open form.
#[derive(Clone, Debug)]
pub struct FormSession {
    /// The `form.create` node.
    pub feature: FeatureId,
    /// The Form body it makes or edits.
    pub body: BodyId,
    /// Whether Create Form made the node in this session.
    pub created: bool,
    /// The design right after entering (`None` until the rollback was applied): while it is
    /// unchanged, the newest undo entry is the session's own.
    entered: Option<Revision>,
    /// Whether entering made an undo entry ("Create Form", or "Edit Form" for a marker move).
    has_entry: bool,
    /// Where the marker goes on Finish, if the timeline was rolled back to the form.
    resume: Option<Resume>,
}

impl FormSession {
    /// Whether the timeline was rolled back to the form.
    pub fn is_rolled_back(&self) -> bool {
        self.resume.is_some()
    }

    /// Whether the design still has the state the session works in (see the module docs).
    fn is_alive(&self, t: &Timeline) -> bool {
        let Some((i, node)) = t.node(self.feature) else {
            return false;
        };
        let undone = self.resume.is_some_and(|r| {
            let index = r.index(t);
            index > i + 1 && t.marker() >= index
        });
        !node.suppressed && t.marker() > i && !undone
    }
}

/// The body of a `form.create` node, `None` for other features.
fn form_body(design: &Design, id: FeatureId) -> Option<BodyId> {
    let (_, node) = design.timeline().node(id)?;
    let f = node.feature.get().as_any().downcast_ref::<FormFeature>()?;
    Some(f.replaces.unwrap_or(BodyId {
        origin: id,
        slot: 0,
    }))
}

/// Where Finish Form inserts a conversion of `body`, the output of node `feature`: after the
/// node and after every conversion that keeps the Form body. `None` when the body is already
/// replaced by a conversion, or a later form edits it (that one's Finish converts it).
fn convert_index(t: &Timeline, feature: FeatureId, body: BodyId) -> Option<usize> {
    let (at, _) = t.node(feature)?;
    let mut index = at + 1;
    for (i, n) in t.nodes().enumerate().skip(at + 1) {
        let f = n.feature.get().as_any();
        if let Some(c) = f.downcast_ref::<FormConvertFeature>()
            && c.body == body
        {
            match c.output {
                OutputMode::Replace => return None,
                OutputMode::NewBody => index = i + 1,
            }
        }
        if f.downcast_ref::<FormFeature>()
            .is_some_and(|c| c.replaces == Some(body))
        {
            return None;
        }
    }
    Some(index)
}

/// The control-frame overlay of the open form, rebuilt when what it shows changes.
struct Frame {
    cage: Arc<SubdCage>,
    worlds: Vec<Transform>,
    display: FormDisplay,
    list: OverlayList,
}

/// The Form environment's state in one document.
pub struct FormLayer {
    session: Option<FormSession>,
    display: FormDisplay,
    /// The node added by Create Form, opened once the document has it.
    created: Option<Rc<Cell<Option<FeatureId>>>>,
    /// A node to open at the next update.
    open: Option<FeatureId>,
    finish: bool,
    cancel: bool,
    frame: Option<Frame>,
    /// One value for the layer's lifetime: the scene compares tessellators by identity.
    cage_tessellator: Arc<dyn BodyTessellator>,
}

impl Default for FormLayer {
    fn default() -> Self {
        FormLayer {
            session: None,
            display: FormDisplay::default(),
            created: None,
            open: None,
            finish: false,
            cancel: false,
            frame: None,
            cage_tessellator: Arc::new(CageTessellator),
        }
    }
}

impl std::fmt::Debug for FormLayer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("FormLayer")
            .field("session", &self.session)
            .field("display", &self.display)
            .finish_non_exhaustive()
    }
}

impl FormLayer {
    /// The open form.
    pub fn session(&self) -> Option<&FormSession> {
        self.session.as_ref()
    }

    /// Whether a form is open or about to be opened.
    pub fn is_busy(&self) -> bool {
        self.session.is_some() || self.open.is_some() || self.created.is_some()
    }

    /// How the open form is displayed.
    pub fn display(&self) -> FormDisplay {
        self.display
    }

    /// Changes how the open form is displayed (kept for the document's next session).
    pub fn set_display(&mut self, d: FormDisplay) {
        self.display = d;
    }

    /// Opens `form.create` node `id` at the next frame.
    pub fn request_open(&mut self, id: FeatureId) {
        self.open = Some(id);
    }

    /// Finish Form, at the next frame.
    pub fn request_finish(&mut self) {
        self.finish = true;
    }

    /// Esc, at the next frame: leaves an unedited form as if it had not been entered.
    pub fn request_cancel(&mut self) {
        self.cancel = true;
    }

    fn start(&mut self, cx: &mut AppCx<'_>, id: FeatureId, created: bool) {
        if let Some(s) = &self.session {
            if s.feature != id {
                cx.notify(Notification::info(
                    "Another form is open",
                    "Finish it before editing this one.",
                ));
            }
            return;
        }
        let env = cx.env();
        let in_sketch = env.contexts.contains(&SKETCH_CONTEXT);
        let direct = env.design.meta().mode == DesignMode::Direct;
        let t = env.design.timeline();
        let (Some(body), Some((i, node))) = (form_body(env.design, id), t.node(id)) else {
            return;
        };
        let refused = if in_sketch {
            Some("Finish the open sketch first.")
        } else if direct {
            Some("Forms are edited in the timeline, which direct modeling does not have.")
        } else if node.suppressed {
            Some("Unsuppress the form first.")
        } else {
            None
        };
        if let Some(why) = refused {
            cx.notify(Notification::info("Cannot edit the form", why));
            return;
        }
        let at = i + 1;
        let moves = t.marker() != at;
        // A marker before the form moves forward and stays after the form.
        let resume = (t.marker() > at).then(|| match t.node_at(t.marker()) {
            Some(n) => Resume::Before(n.id),
            None => Resume::End,
        });
        if moves {
            cx.submit(CommitBatch {
                label: "Edit Form".into(),
                commands: vec![Command::SetMarker { index: at }],
            });
        }
        tracing::debug!(feature = ?id, created, ?resume, "form session started");
        self.session = Some(FormSession {
            feature: id,
            body,
            created,
            entered: None,
            has_entry: created || moves,
            resume,
        });
        cx.selection_mut().clear();
        cx.enter_context(FORM_CONTEXT);
        cx.request_repaint();
    }

    fn end(&mut self, cx: &mut AppCx<'_>) {
        if let Some(s) = self.session.take() {
            tracing::debug!(feature = ?s.feature, "form session ended");
        }
        self.frame = None;
        cx.exit_context(FORM_CONTEXT);
        cx.request_repaint();
    }

    /// The commands of Finish Form.
    fn finish_commands(s: &FormSession, design: &Design, output: FinishOutput) -> Vec<Command> {
        let t = design.timeline();
        let mut commands = Vec::new();
        let mut marker = s.resume.map(|r| r.index(t));
        if output == FinishOutput::Brep
            && let Some(at) = convert_index(t, s.feature, s.body)
            && let Some((_, node)) = t.node(s.feature)
        {
            commands.push(Command::AddFeature {
                at: Some(at),
                feature: FeatureBox::new(FormConvertFeature::brep(s.body, BrepOpts::default())),
                context: node.context,
                name: None,
            });
            marker = marker.map(|m| if at <= m { m + 1 } else { m });
        }
        commands.extend(marker.map(|index| Command::SetMarker { index }));
        commands
    }

    fn finish_session(&mut self, cx: &mut AppCx<'_>) {
        let Some(s) = &self.session else { return };
        let commands = Self::finish_commands(s, cx.env().design, super::prefs::finish_output());
        if !commands.is_empty() {
            cx.submit(CommitBatch {
                label: "Finish Form".into(),
                commands,
            });
        }
        self.end(cx);
    }

    fn cancel_session(&mut self, cx: &mut AppCx<'_>) {
        let Some(s) = &self.session else { return };
        if s.entered != Some(cx.env().design.revision()) {
            cx.notify(Notification::info(
                "The form has changes",
                "Use Finish Form to keep them, or undo them first.",
            ));
            return;
        }
        // Nothing changed since: the newest undo entry is "Create Form" or "Edit Form".
        if s.has_entry {
            cx.undo();
        }
        self.end(cx);
    }

    /// The display mode's tessellator and overlays.
    fn show(&mut self, cx: &AppCx<'_>, out: &mut LayerOut<'_>) {
        let Some(body) = self.session.as_ref().map(|s| s.body) else {
            return;
        };
        if self.display == FormDisplay::Box {
            let same = out
                .scene
                .body_tessellators()
                .filter(|m| m.0.len() == 1 && m.0.contains_key(&body));
            *out.body_tessellators = Some(same.cloned().unwrap_or_else(|| {
                Arc::new(BodyTessellators(
                    [(body, Arc::clone(&self.cage_tessellator))].into(),
                ))
            }));
        }
        if self.display == FormDisplay::Smooth {
            self.frame = None;
            return;
        }
        let env = cx.env();
        let Some(BodyGeom::Form(form)) = env.evaluated.body(body).map(|b| &b.geom) else {
            return;
        };
        let worlds = worlds(out.scene, body);
        let current = self.frame.as_ref().is_some_and(|f| {
            f.display == self.display && Arc::ptr_eq(&f.cage, form.cage()) && f.worlds == worlds
        });
        if !current {
            let mut list = OverlayList::new();
            for w in &worlds {
                let edges = self.display == FormDisplay::ControlFrame;
                control_frame(&mut list, form.cage(), w, edges);
            }
            self.frame = Some(Frame {
                cage: Arc::clone(form.cage()),
                worlds,
                display: self.display,
                list,
            });
        }
        if let Some(f) = &self.frame {
            out.overlays.append(&f.list);
        }
    }
}

/// The body → world transforms of the displayed instances of `body`.
fn worlds(scene: &SceneAdapter, body: BodyId) -> Vec<Transform> {
    scene
        .pick_map()
        .instances_of(body)
        .into_iter()
        .filter_map(|i| scene.instance_world(body, i))
        .collect()
}

/// Create Form: adds the node; the layer opens it once the document has it.
pub(super) fn create_form(cx: &mut AppCx<'_>) {
    let cage = match starter_cage() {
        Ok(c) => c,
        Err(e) => {
            cx.notify(Notification::error("Cannot create a form", e.to_string()));
            return;
        }
    };
    let cell = Rc::new(Cell::new(None));
    let Some(l) = cx.doc_layer::<FormLayer>() else {
        return;
    };
    l.created = Some(Rc::clone(&cell));
    cx.apply_document("Create Form", move |doc| {
        let context = doc.active_component();
        let mut tx = doc.transaction("Create Form");
        let out = tx.apply(Command::AddFeature {
            at: None,
            feature: FeatureBox::new(FormFeature::new(cage)),
            context,
            name: None,
        })?;
        tx.commit();
        cell.set(out.created.iter().find_map(|c| match c {
            amg_doc::CreatedId::Feature(id) => Some(*id),
            _ => None,
        }));
        Ok(())
    });
}

impl DocLayer for FormLayer {
    fn update(&mut self, cx: &mut AppCx<'_>, out: &mut LayerOut<'_>) {
        // The document applied Create Form at the end of the last frame (or refused it).
        if let Some(id) = self.created.take().and_then(|c| c.get()) {
            self.start(cx, id, true);
        } else if let Some(id) = self.open.take() {
            self.start(cx, id, false);
        } else if let Some(s) = &mut self.session {
            // From the second update on, the entry's own commands are applied.
            let env = cx.env();
            if s.is_alive(env.design.timeline()) {
                s.entered.get_or_insert(env.design.revision());
            } else {
                self.abandon(cx);
            }
        }
        // Requests wait until the session is fully open.
        if self.session.as_ref().is_none_or(|s| s.entered.is_some()) {
            let finish = std::mem::take(&mut self.finish);
            let cancel = std::mem::take(&mut self.cancel);
            if finish {
                self.finish_session(cx);
            } else if cancel {
                self.cancel_session(cx);
            }
        }
        if self.session.is_none() {
            return;
        }
        self.show(cx, out);
        // The session's own tool runs whenever no other does (not inside a sketch that was
        // opened from the form, which restarts its own).
        let env = cx.env();
        if out.active_tool.is_none()
            && env.workspace == DESIGN
            && env.contexts.last() == Some(&FORM_CONTEXT)
        {
            cx.run_command(FORM_SELECT_CMD);
        }
    }

    fn prepare_save(&self, design: &mut DesignSnapshot) {
        let Some(r) = self.session.as_ref().and_then(|s| s.resume) else {
            return;
        };
        let index = r.index(design.timeline());
        // The index is inside the timeline, so this cannot fail.
        if let Err(e) = Arc::make_mut(design).set_marker(index) {
            tracing::error!("timeline marker not restored in the saved file: {e}");
        }
    }
}

impl FormLayer {
    /// The document left the session (see the module docs).
    fn abandon(&mut self, cx: &mut AppCx<'_>) {
        // A form deleted while the timeline was rolled back to it: roll forward again.
        if let Some(s) = &self.session
            && let Some(r) = s.resume
        {
            let t = cx.env().design.timeline();
            let index = r.index(t);
            if !t.contains(s.feature) && t.marker() != index {
                cx.submit(CommitBatch {
                    label: "Finish Form".into(),
                    commands: vec![Command::SetMarker { index }],
                });
            }
        }
        self.end(cx);
    }
}
