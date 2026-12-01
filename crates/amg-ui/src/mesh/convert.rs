//! [`ConvertTool`]: the Convert Mesh dialog (MESH-13), hand-built like the other Phase 1 mesh
//! dialogs ([`MeshOpTool`](super::tool::MeshOpTool)).
//!
//! - **Mesh body** field (preselection, then the hovered body, then the design's only mesh
//!   body), **Method** (Prismatic, MESH-25: fitted analytic faces; Faceted: one planar face
//!   per flat region), **Planar tolerance** and **Coplanar angle** expressions, and **Hide
//!   source mesh** (on by default, like Fusion: the mesh body stays in the design, hidden).
//! - The dialog starts on Prismatic. Until the user picks a method, a failed prismatic
//!   preview switches it to Faceted and says why ([`PRISMATIC_FALLBACK`]).
//! - The `mesh.convert` feature is previewed through `Document::preview` (latest-wins,
//!   cancellable job); the dialog shows the face count of the previewed solid. OK commits one
//!   undoable batch "Convert Mesh": the feature plus, with Hide source mesh, the source body's
//!   visibility.
//! - [`ConvertMenu`] adds Convert Mesh… to the viewport and browser context menus of a mesh
//!   body.

use std::borrow::Cow;

use amg_brep::geom::GeomClass;
use amg_doc::{
    BodyGeom, BodyId, BodyProps, Command as DocCommand, Diagnostic, Evaluated, FeatureBox, Health,
};
use amg_features::mesh::to_brep::ConvertMethod;
use amg_jobs::JobState;

use super::analysis::{body_label, mesh_bodies, mesh_of};
use super::ops::{MeshOp, OpParams};
use crate::app::{CmdEnv, CommitBatch};
use crate::browser::NodeKey;
use crate::command::{CmdId, Enablement};
use crate::input::ViewportEvent;
use crate::marking::{ContextMenuProvider, ContextTarget};
use crate::pick::PickTarget;
use crate::preview::PreviewState;
use crate::select::{EntityFilter, SelItem, SelectTool};
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame, SelectionField, toggle};

/// Label of the document's preview job (`Document::preview`).
const PREVIEW_JOB: &str = "Preview";

/// Tooltip of the Prismatic method.
pub const PRISMATIC_NOTE: &str = "Prismatic (MESH-25): fitted planes, cylinders, cones, spheres \
     and tori, trimmed by their intersections; curved areas no surface fits stay planar facets";

/// Tooltip of the Faceted method.
pub const FACETED_NOTE: &str = "Faceted: one planar face per flat region of the mesh";

/// Start of the note shown when a failed prismatic preview switched the dialog to Faceted.
pub const PRISMATIC_FALLBACK: &str = "Prismatic fit failed, using Faceted";

/// Undo label of the commit.
pub const UNDO_LABEL: &str = "Convert Mesh";

/// What the preview was last requested for.
#[derive(Clone, Debug, PartialEq)]
struct PreviewKey {
    body: BodyId,
    method: Method,
    params: OpParams,
}

fn body_of(i: &SelItem) -> Option<BodyId> {
    match i.target {
        PickTarget::Body {
            body, sub: None, ..
        } => Some(body),
        _ => None,
    }
}

fn body_item(body: BodyId) -> Option<SelItem> {
    SelItem::from_target(PickTarget::Body {
        body,
        instance: 0,
        sub: None,
    })
}

/// The method choice of the dialog.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum Method {
    Faceted,
    Prismatic,
}

impl Method {
    fn convert(self) -> ConvertMethod {
        match self {
            Method::Faceted => ConvertMethod::Faceted,
            Method::Prismatic => ConvertMethod::Prismatic,
        }
    }
}

/// The Convert Mesh dialog tool.
pub struct ConvertTool {
    params: OpParams,
    method: Method,
    /// True until the user picks a method: a failed prismatic preview then falls back.
    auto_method: bool,
    /// Why the dialog fell back to Faceted.
    fallback: Option<String>,
    picker: SelectTool,
    bodies: Vec<SelItem>,
    bodies_active: bool,
    hide_source: bool,
    previewed: Option<PreviewKey>,
}

impl std::fmt::Debug for ConvertTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ConvertTool")
            .field("params", &self.params)
            .field("bodies", &self.bodies.len())
            .field("hide_source", &self.hide_source)
            .finish_non_exhaustive()
    }
}

impl ConvertTool {
    /// The tool: the preselected mesh body, else the hovered one, else the design's only mesh
    /// body.
    pub fn new(init: &ToolInit<'_>) -> ConvertTool {
        let ev = init.env.evaluated;
        let is_mesh = |i: &SelItem| body_of(i).is_some_and(|b| mesh_of(ev, b).is_some());
        let mut bodies: Vec<SelItem> = init
            .preselection
            .iter()
            .filter(|i| is_mesh(i))
            .take(1)
            .cloned()
            .collect();
        if bodies.is_empty()
            && let Some(h) = init.env.hovered
            && let Some(b) = h.target.body()
            && mesh_of(ev, b).is_some()
            && let Some(item) = body_item(b)
        {
            bodies.push(item);
        }
        if bodies.is_empty() {
            let mut all = mesh_bodies(ev);
            if let (Some(only), None) = (all.next(), all.next())
                && let Some(item) = body_item(only)
            {
                bodies.push(item);
            }
        }
        ConvertTool {
            params: OpParams::new(MeshOp::Convert),
            method: Method::Prismatic,
            auto_method: true,
            fallback: None,
            picker: SelectTool::default(),
            bodies_active: bodies.is_empty(),
            bodies,
            hide_source: true,
            previewed: None,
        }
    }

    /// The dialog state (tests read it).
    pub fn params(&self) -> &OpParams {
        &self.params
    }

    /// Whether the dialog converts with the prismatic method (tests read it).
    pub fn is_prismatic(&self) -> bool {
        self.method == Method::Prismatic
    }

    /// Whether OK hides the source mesh body.
    pub fn hide_source(&self) -> bool {
        self.hide_source
    }

    fn body(&self) -> Option<BodyId> {
        self.bodies.iter().find_map(body_of)
    }

    /// The feature the dialog describes now, or why there is none.
    fn build(&self, env: &CmdEnv<'_>) -> Result<(FeatureBox, PreviewKey), Cow<'static, str>> {
        let body = self.body().ok_or("Select the mesh body")?;
        if mesh_of(env.evaluated, body).is_none() {
            return Err("The body must be a mesh body".into());
        }
        if let Some(e) = self
            .params
            .first_error(env.design.params(), &env.design.meta().default_units)
        {
            return Err(e.into());
        }
        let feature = FeatureBox::new(
            self.params
                .convert_feature_with(body, self.method.convert())?,
        );
        Ok((
            feature,
            PreviewKey {
                body,
                method: self.method,
                params: self.params.clone(),
            },
        ))
    }

    fn add_command(env: &CmdEnv<'_>, feature: FeatureBox) -> DocCommand {
        DocCommand::AddFeature {
            at: None,
            feature,
            context: env.active_component,
            name: None,
        }
    }
}

/// The node a preview added (the one the authored design does not have).
fn preview_node(env: &CmdEnv<'_>, ev: &Evaluated) -> Option<amg_doc::FeatureId> {
    let timeline = env.design.timeline();
    ev.nodes()
        .find(|(id, _)| timeline.node(*id).is_none())
        .map(|(id, _)| id)
}

/// Faces, solids and faces per surface class of the previewed B-rep body.
type PreviewResult = (u32, usize, Vec<(GeomClass, u32)>);

/// The previewed B-rep body ([`PreviewResult`]).
fn preview_result(env: &CmdEnv<'_>, ev: &Evaluated) -> Option<PreviewResult> {
    let node = preview_node(env, ev)?;
    ev.bodies()
        .filter(|(id, _)| id.origin == node)
        .find_map(|(_, b)| match &b.geom {
            BodyGeom::Solid(s) => s.brep().map(|s| {
                let mut classes: Vec<(GeomClass, u32)> = Vec::new();
                for f in s.faces() {
                    let c = s.surface(f).class();
                    match classes.iter_mut().find(|(k, _)| *k == c) {
                        Some((_, n)) => *n += 1,
                        None => classes.push((c, 1)),
                    }
                }
                (s.count(amg_brep::SubKind::Face), s.solids().len(), classes)
            }),
            _ => None,
        })
}

/// "10 planar faces", or "12 faces: 8 planar, 4 cylindrical".
fn face_summary(faces: u32, classes: &[(GeomClass, u32)]) -> String {
    let name = |c: GeomClass| match c {
        GeomClass::Plane => "planar",
        GeomClass::Cylinder => "cylindrical",
        GeomClass::Cone => "conical",
        GeomClass::Sphere => "spherical",
        GeomClass::Torus => "toroidal",
        GeomClass::BSpline => "B-spline",
        _ => "other",
    };
    match classes {
        [(c, _)] => format!("{faces} {} faces", name(*c)),
        _ => {
            let parts: Vec<String> = classes
                .iter()
                .map(|(c, n)| format!("{n} {}", name(*c)))
                .collect();
            format!("{faces} faces: {}", parts.join(", "))
        }
    }
}

/// The error of a finished preview: a failed job or an error on the preview node.
fn preview_error(env: &CmdEnv<'_>, state: &PreviewState) -> Option<String> {
    match state {
        PreviewState::Failed(m) => Some(m.clone()),
        PreviewState::Ready(e) => match preview_node(env, e).and_then(|n| e.node(n)) {
            Some(n) => match &n.health {
                Health::Error(d) => Some(d.message.clone()),
                _ => None,
            },
            None => None,
        },
        _ => None,
    }
}

/// Progress of the running preview job, `0..=1`.
fn preview_progress(env: &CmdEnv<'_>) -> Option<f32> {
    env.jobs
        .jobs()
        .into_iter()
        .find(|j| j.label == PREVIEW_JOB)
        .map(|j| match j.state {
            JobState::Running(p) => p.fraction,
            _ => 0.0,
        })
}

impl Tool for ConvertTool {
    fn id(&self) -> CmdId {
        MeshOp::Convert.cmd()
    }

    fn label(&self) -> Cow<'static, str> {
        MeshOp::Convert.title().into()
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        self.picker.input(ev, cx)
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        // A failed prismatic preview switches an untouched dialog to Faceted.
        if self.auto_method
            && self.method == Method::Prismatic
            && self
                .previewed
                .as_ref()
                .is_some_and(|k| k.method == Method::Prismatic)
        {
            let state = cx.preview().state().clone();
            if let Some(why) = preview_error(&cx.env(), &state) {
                self.method = Method::Faceted;
                self.fallback = Some(format!("{PRISMATIC_FALLBACK}: {why}"));
            }
        }
        let built = {
            let env = cx.env();
            self.build(&env)
                .map(|(f, key)| (Self::add_command(&env, f), key))
        };
        match built {
            Ok((cmd, key)) => {
                if self.previewed.as_ref() != Some(&key) {
                    self.previewed = Some(key);
                    cx.preview().set(cmd);
                }
            }
            Err(_) => {
                if self.previewed.take().is_some() {
                    cx.preview().clear();
                }
            }
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let state = cx.preview().state().clone();
        let (params, prefs, ok, health, computing, progress, info, result) = {
            let env = cx.env();
            let ok = match self.build(&env) {
                Ok(_) => Enablement::Enabled,
                Err(why) => Enablement::Disabled(why),
            };
            let (health, result) = match &state {
                PreviewState::Ready(e) => {
                    let h = preview_node(&env, e)
                        .and_then(|n| e.node(n))
                        .map(|n| n.health.clone());
                    (h, preview_result(&env, e))
                }
                PreviewState::Failed(m) => (
                    Some(Health::Error(Diagnostic {
                        message: m.clone(),
                        cause: None,
                        entities: Vec::new(),
                    })),
                    None,
                ),
                _ => (None, None),
            };
            let computing = matches!(state, PreviewState::Pending | PreviewState::Computing);
            let info = self.body().and_then(|b| {
                mesh_of(env.evaluated, b)
                    .map(|m| format!("Body {}: {} triangles", body_label(b), m.face_count()))
            });
            (
                env.design.params().clone(),
                env.design.meta().default_units.clone(),
                ok,
                health,
                computing,
                preview_progress(&env),
                info,
                result,
            )
        };
        let mut cancel_preview = false;
        let action = DialogFrame::new(MeshOp::Convert.title())
            .banner(health.as_ref())
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                SelectionField::new(
                    "Mesh body",
                    &mut self.bodies,
                    EntityFilter::BODY,
                    &mut self.bodies_active,
                )
                .limits(1, Some(1))
                .mirror(cx.selection_mut())
                .show(ui);
                if let Some(info) = &info {
                    ui.weak(info);
                }
                ui.horizontal(|ui| {
                    ui.label("Method");
                    let p = ui
                        .radio_value(&mut self.method, Method::Prismatic, "Prismatic")
                        .on_hover_text(PRISMATIC_NOTE);
                    let f = ui
                        .radio_value(&mut self.method, Method::Faceted, "Faceted")
                        .on_hover_text(FACETED_NOTE);
                    if p.clicked() || f.clicked() {
                        self.auto_method = false;
                        self.fallback = None;
                    }
                });
                if let Some(note) = &self.fallback {
                    ui.weak(note);
                }
                self.params.ui(ui, &params, &prefs);
                toggle(ui, "Hide source mesh", &mut self.hide_source);
                if let Some((faces, solids, classes)) = result {
                    let what = match solids {
                        0 => "an open surface body".to_owned(),
                        1 => "1 solid".to_owned(),
                        n => format!("{n} solids"),
                    };
                    ui.weak(format!(
                        "Result: {what} with {}",
                        face_summary(faces, &classes)
                    ));
                }
                if computing {
                    ui.horizontal(|ui| {
                        crate::busy::spinner(ui);
                        match progress {
                            Some(p) if p > 0.0 => {
                                ui.add(
                                    egui::ProgressBar::new(p.clamp(0.0, 1.0))
                                        .desired_width(120.0)
                                        .text("Preview"),
                                );
                            }
                            _ => {
                                ui.label("Computing preview…");
                            }
                        }
                        if ui.button("Stop preview").clicked() {
                            cancel_preview = true;
                        }
                    });
                }
            });
        if cancel_preview {
            cx.preview().clear();
        }
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::BODY
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some("Convert Mesh: pick the mesh body, then OK (Enter) or Esc".into())
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        if reason != FinishReason::Commit {
            return None;
        }
        let env = cx.env();
        let (feature, key) = self.build(&env).ok()?;
        let mut commands = vec![Self::add_command(&env, feature)];
        if self.hide_source {
            let props = env.design.body_props(key.body);
            if props.visible {
                commands.push(DocCommand::SetBodyProps {
                    body: key.body,
                    props: BodyProps {
                        visible: false,
                        ..props
                    },
                });
            }
        }
        Some(CommitBatch {
            label: UNDO_LABEL.to_owned(),
            commands,
        })
    }
}

/// The body of a browser row key `body/<feature>:<slot>[@path]`.
fn browser_body(key: &NodeKey) -> Option<BodyId> {
    let rest = key.as_str().strip_prefix("body/")?;
    let base = rest.split('@').next()?;
    let (f, s) = base.split_once(':')?;
    Some(BodyId {
        origin: amg_doc::FeatureId(f.parse().ok()?),
        slot: s.parse().ok()?,
    })
}

/// "Convert Mesh…" in the viewport and browser context menus of a mesh body.
#[derive(Debug)]
pub struct ConvertMenu;

impl ContextMenuProvider for ConvertMenu {
    fn fill(&self, env: &CmdEnv<'_>, target: &ContextTarget<'_>, out: &mut Vec<CmdId>) {
        let body = match target {
            ContextTarget::Viewport(Some(item)) => item.target.body(),
            ContextTarget::Browser(key) => browser_body(key),
            _ => None,
        };
        if body.is_some_and(|b| mesh_of(env.evaluated, b).is_some()) {
            out.push(MeshOp::Convert.cmd());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn face_summaries_name_the_surface_classes() {
        assert_eq!(
            face_summary(10, &[(GeomClass::Plane, 10)]),
            "10 planar faces"
        );
        assert_eq!(
            face_summary(12, &[(GeomClass::Plane, 8), (GeomClass::Cylinder, 4)]),
            "12 faces: 8 planar, 4 cylindrical"
        );
    }

    #[test]
    fn browser_keys_parse_to_bodies() {
        let b = browser_body(&NodeKey::owned("body/12:3@4.5".into())).expect("body");
        assert_eq!(b.origin.0, 12);
        assert_eq!(b.slot, 3);
        assert!(browser_body(&NodeKey::owned("component/2".into())).is_none());
    }
}
