//! MESH-15: the Soft Move tool (direct edit of a mesh body). Pick faces (each brings its face
//! group), drag the UI-06 triad at the groups' centroid or type the move, choose the falloff,
//! OK commits one undoable `mesh.soft_move` feature (parametric: its fields become model
//! parameters).
//!
//! **Drag preview.** While the triad is dragged nothing is recomputed: a job builds an
//! [`amg_mesh::SoftPreview`] once per body, groups and falloff (the faces the move touches,
//! decimated to [`amg_mesh::SOFT_PREVIEW_FACES`] when there are more), and each drag frame
//! only moves its vertices ([`SoftPreview::update`], about 1 ms on a 1 M-triangle mesh, bench
//! `mesh_soft`) and draws them as a tool overlay. When the drag ends, the feature is previewed
//! through `Document::preview` like the other mesh dialogs (a cancellable job).

use std::borrow::Cow;
use std::sync::Arc;

use amg_core::math::glam::EulerRot;
use amg_core::{Dimension, Mat3, Point3, Transform, Vec3};
use amg_doc::{BodyId, Command as DocCommand, Expr, FeatureBox, UnitPrefs};
use amg_features::mesh::{
    FalloffKind, MeshSoftMoveFeature, OutputMode, SoftMoveParams, soft_move_transform,
};
use amg_jobs::{JobCtx, JobHandle, SpawnOptions};
use amg_mesh::{FaceId, IndexedMesh, MeshError, SOFT_PREVIEW_FACES, SoftPreview};
use amg_render::{DepthMode, LineStyle, OverlayList};

use super::analysis::{body_label, mesh_of};
use super::ops::group_refs;
use crate::app::{CmdEnv, CommitBatch};
use crate::command::{CmdId, Enablement};
use crate::input::ViewportEvent;
use crate::manip::{self, DragValue, GizmoPart, GizmoPrim, ManipEvent, Manipulators, TriadPart};
use crate::pick::PickTarget;
use crate::select::{EntityFilter, SelItem, SelectTool};
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{ChoiceField, DialogAction, DialogFrame, ExprInput, SelectionField, toggle};

/// The Soft Move command (MESH tab, Modify group).
pub const SOFT_MOVE_CMD: CmdId = CmdId("mesh.soft_move");

/// Id of the triad gizmo.
const TRIAD_ID: u32 = 1;

/// Field labels of the move, in `values` order.
const FIELDS: [(&str, Dimension); 6] = [
    ("X", Dimension::LENGTH),
    ("Y", Dimension::LENGTH),
    ("Z", Dimension::LENGTH),
    ("Rotate X", Dimension::ANGLE),
    ("Rotate Y", Dimension::ANGLE),
    ("Rotate Z", Dimension::ANGLE),
];

/// Fill of the drag-preview overlay (linear RGBA).
const PREVIEW_FILL: [f32; 4] = [0.95, 0.45, 0.08, 0.45];
/// Outline of the drag-preview region.
const PREVIEW_LINE: [f32; 4] = [0.95, 0.35, 0.02, 1.0];

/// What the drag proxy is built for.
#[derive(Clone, Debug, PartialEq)]
struct ProxyKey {
    body: BodyId,
    mesh: usize,
    faces: Vec<u32>,
    falloff: FalloffKind,
    radius_bits: u64,
}

/// What the document preview was last requested for.
#[derive(Clone, Debug, PartialEq)]
struct PreviewKey {
    body: BodyId,
    mesh: usize,
    feature: String,
}

type ProxyJob = JobHandle<Arc<SoftPreview>, MeshError>;

/// The Soft Move dialog tool.
pub struct SoftMoveTool {
    picker: SelectTool,
    faces: Vec<SelItem>,
    faces_active: bool,
    /// `[tx, ty, tz, rx, ry, rz]` as typed (expressions).
    texts: [String; 6],
    falloff: FalloffKind,
    radius: String,
    new_body: bool,
    /// The body the radius default was sized for.
    fitted: Option<BodyId>,
    manips: Manipulators,
    /// The triad part and the values when the current drag began.
    drag_base: Option<(TriadPart, [f64; 6])>,
    units: UnitPrefs,
    proxy: Option<(ProxyKey, Arc<SoftPreview>)>,
    proxy_job: Option<(ProxyKey, ProxyJob)>,
    /// Scratch positions of the overlay (reused per frame).
    moved: Vec<Point3>,
    previewed: Option<PreviewKey>,
    /// Drag frames drawn (tests).
    drag_frames: u64,
    /// Proxy build that failed (not retried until the key changes).
    proxy_failed: Option<ProxyKey>,
    /// The pivot and move values as of the last update.
    current: Option<(Point3, [f64; 6])>,
}

impl std::fmt::Debug for SoftMoveTool {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("SoftMoveTool")
            .field("faces", &self.faces.len())
            .field("texts", &self.texts)
            .field("falloff", &self.falloff)
            .field("radius", &self.radius)
            .finish_non_exhaustive()
    }
}

/// Triangle indices of mesh faces among `items` (one body: the first one's).
fn picked(items: &[SelItem]) -> Option<(BodyId, Vec<u32>)> {
    let body = items.iter().find_map(|i| match i.target {
        PickTarget::Body {
            body,
            sub: Some((amg_doc::TopoKind::Face, _)),
            ..
        } => Some(body),
        _ => None,
    })?;
    let mut v: Vec<u32> = items
        .iter()
        .filter_map(|i| match i.target {
            PickTarget::Body {
                body: b,
                sub: Some((amg_doc::TopoKind::Face, f)),
                ..
            } if b == body => Some(f),
            _ => None,
        })
        .collect();
    v.sort_unstable();
    v.dedup();
    Some((body, v))
}

/// Every face of the groups the picked triangles belong to (sorted).
fn group_faces(mesh: &IndexedMesh, picked: &[u32]) -> Vec<FaceId> {
    let mut groups: Vec<_> = picked
        .iter()
        .filter(|&&f| (f as usize) < mesh.face_count())
        .map(|&f| mesh.groups.group_of(FaceId(f)))
        .collect();
    groups.sort_unstable();
    groups.dedup();
    let mut faces: Vec<FaceId> = groups
        .into_iter()
        .flat_map(|g| mesh.groups.faces_of(g).collect::<Vec<_>>())
        .collect();
    faces.sort_unstable();
    faces
}

/// `[tx, ty, tz, rx, ry, rz]` of a move `delta` of the point `pivot`.
fn values_of(delta: &Transform, pivot: Point3) -> [f64; 6] {
    let t = delta.transform_point3(pivot) - pivot;
    let q = amg_core::Quat::from_mat3(&delta.matrix3);
    let (rz, ry, rx) = q.to_euler(EulerRot::ZYX);
    [t.x, t.y, t.z, rx, ry, rz]
}

impl SoftMoveTool {
    /// The tool, taking the preselected mesh faces.
    pub fn new(init: &ToolInit<'_>) -> SoftMoveTool {
        let ev = init.env.evaluated;
        let faces: Vec<SelItem> = init
            .preselection
            .iter()
            .filter(|i| {
                matches!(
                    i.target,
                    PickTarget::Body {
                        sub: Some((amg_doc::TopoKind::Face, _)),
                        ..
                    }
                ) && i.target.body().is_some_and(|b| mesh_of(ev, b).is_some())
            })
            .cloned()
            .collect();
        let zero = |d: Dimension| match d {
            Dimension::ANGLE => "0 deg".to_owned(),
            _ => "0 mm".to_owned(),
        };
        SoftMoveTool {
            picker: SelectTool::default(),
            faces_active: true,
            faces,
            texts: FIELDS.map(|(_, d)| zero(d)),
            falloff: FalloffKind::Smooth,
            radius: "10 mm".to_owned(),
            new_body: false,
            fitted: None,
            manips: Manipulators::new(),
            drag_base: None,
            units: init.env.design.meta().default_units.clone(),
            proxy: None,
            proxy_job: None,
            moved: Vec::new(),
            previewed: None,
            drag_frames: 0,
            proxy_failed: None,
            current: None,
        }
    }

    /// The move fields as typed: `[X, Y, Z, Rotate X, Rotate Y, Rotate Z]`.
    pub fn texts(&self) -> &[String; 6] {
        &self.texts
    }

    /// Sets a move field's text (scripting and tests).
    pub fn set_text(&mut self, index: usize, text: impl Into<String>) {
        if let Some(t) = self.texts.get_mut(index) {
            *t = text.into();
        }
    }

    /// The falloff profile.
    pub fn falloff(&self) -> FalloffKind {
        self.falloff
    }

    /// Sets the falloff profile and radius text.
    pub fn set_falloff(&mut self, kind: FalloffKind, radius: impl Into<String>) {
        self.falloff = kind;
        self.radius = radius.into();
    }

    /// Create a new body instead of replacing the mesh.
    pub fn set_new_body(&mut self, on: bool) {
        self.new_body = on;
    }

    /// The drag proxy, once built.
    pub fn drag_proxy(&self) -> Option<&Arc<SoftPreview>> {
        self.proxy.as_ref().map(|(_, p)| p)
    }

    /// Drag frames that drew the proxy overlay.
    pub fn drag_frames(&self) -> u64 {
        self.drag_frames
    }

    /// The triad (centre, while a target is picked).
    pub fn triad(&self) -> Option<&GizmoPrim> {
        self.manips.gizmo(TRIAD_ID)
    }

    /// Applies a triad drag of `part` by `value` from the current values (scripting and tests;
    /// the same path as a mouse drag).
    pub fn drag_part(&mut self, part: TriadPart, value: DragValue, snap: bool) {
        if let Some((pivot, base)) = self.current {
            self.apply_drag(pivot, part, base, value, snap);
        }
    }

    /// The pivot (the groups' area-weighted centroid) as of the last frame.
    pub fn pivot(&self) -> Option<Point3> {
        self.current.map(|(p, _)| p)
    }

    /// The current move values `[tx, ty, tz, rx, ry, rz]` (mm, rad); `None` if a field is
    /// invalid.
    pub fn values(&self, env: &CmdEnv<'_>) -> Option<[f64; 6]> {
        let prefs = &env.design.meta().default_units;
        let mut out = [0.0; 6];
        for (o, (text, (_, dim))) in out.iter_mut().zip(self.texts.iter().zip(FIELDS)) {
            *o = env
                .design
                .params()
                .try_eval(text, Some(dim), prefs)
                .ok()?
                .value;
        }
        Some(out)
    }

    fn radius_value(&self, env: &CmdEnv<'_>) -> Option<f64> {
        if self.falloff == FalloffKind::None {
            return Some(0.0);
        }
        let prefs = &env.design.meta().default_units;
        env.design
            .params()
            .try_eval(&self.radius, Some(Dimension::LENGTH), prefs)
            .ok()
            .map(|q| q.value)
            .filter(|r| r.is_finite() && *r > 0.0)
    }

    /// The picked body, its mesh, the moving faces (whole groups) and their pivot.
    fn target(&self, env: &CmdEnv<'_>) -> Option<Target> {
        let (body, tris) = picked(&self.faces)?;
        let mesh = mesh_of(env.evaluated, body)?;
        let faces = group_faces(&mesh, &tris);
        let pivot = amg_mesh::soft_pivot(&mesh, &faces)?;
        Some(Target {
            body,
            mesh,
            tris,
            faces,
            pivot,
        })
    }

    /// The feature the dialog describes now, or why there is none.
    fn build(&self, env: &CmdEnv<'_>) -> Result<(FeatureBox, PreviewKey), Cow<'static, str>> {
        let t = self.target(env).ok_or("Select faces of a mesh body")?;
        let prefs = &env.design.meta().default_units;
        for ((label, dim), text) in FIELDS.iter().zip(&self.texts) {
            if let Some(m) =
                crate::widgets::check_expr(text, *dim, env.design.params(), prefs).message
            {
                return Err(format!("{label}: {m}").into());
            }
        }
        if self.radius_value(env).is_none() {
            return Err("Radius: must be a length > 0".into());
        }
        let groups = group_refs(&t.mesh, &t.tris);
        if groups.is_empty() {
            return Err("Select faces of a mesh body".into());
        }
        let inline = |s: &String| Expr::Inline(s.as_str().into());
        let feature = MeshSoftMoveFeature {
            body: t.body,
            groups,
            params: SoftMoveParams {
                translate: [
                    inline(&self.texts[0]),
                    inline(&self.texts[1]),
                    inline(&self.texts[2]),
                ],
                rotate: [
                    inline(&self.texts[3]),
                    inline(&self.texts[4]),
                    inline(&self.texts[5]),
                ],
                falloff: self.falloff,
                radius: inline(&self.radius),
            },
            output: if self.new_body {
                OutputMode::NewBody
            } else {
                OutputMode::Replace
            },
        };
        let key = PreviewKey {
            body: t.body,
            mesh: Arc::as_ptr(&t.mesh) as usize,
            feature: serde_json::to_string(&feature).unwrap_or_default(),
        };
        Ok((FeatureBox::new(feature), key))
    }

    fn add_command(env: &CmdEnv<'_>, feature: FeatureBox) -> DocCommand {
        DocCommand::AddFeature {
            at: None,
            feature,
            context: env.active_component,
            name: None,
        }
    }

    fn texts_from_values(&mut self, v: [f64; 6]) {
        for (i, (_, dim)) in FIELDS.iter().enumerate() {
            self.texts[i] = manip::field_text(v[i], *dim, &self.units);
        }
    }

    /// `values = values_of(step · delta(base))` for a drag of `part` by `value`.
    fn apply_drag(
        &mut self,
        pivot: Point3,
        part: TriadPart,
        base: [f64; 6],
        value: DragValue,
        snap: bool,
    ) {
        let prefs = &self.units;
        let base_t = soft_move_transform(pivot, base);
        let step = match value {
            DragValue::Move(v) => {
                let v = if snap {
                    let s = manip::snap_step(Dimension::LENGTH, prefs);
                    Vec3::new(
                        manip::snap(v.x, s),
                        manip::snap(v.y, s),
                        manip::snap(v.z, s),
                    )
                } else {
                    v
                };
                Transform::from_translation(v)
            }
            DragValue::Along(d) => {
                let axis = match part {
                    TriadPart::AxisY => Vec3::Y,
                    TriadPart::AxisZ => Vec3::Z,
                    _ => Vec3::X,
                };
                let d = if snap {
                    manip::snap(d, manip::snap_step(Dimension::LENGTH, prefs))
                } else {
                    d
                };
                Transform::from_translation(axis * d)
            }
            DragValue::Angle(a) => {
                let axis = match part {
                    TriadPart::RotX => Vec3::X,
                    TriadPart::RotY => Vec3::Y,
                    _ => Vec3::Z,
                };
                let a = if snap {
                    manip::snap(a, manip::SNAP_ANGLE)
                } else {
                    a
                };
                let c = base_t.transform_point3(pivot);
                Transform::from_translation(c)
                    * Transform::from_axis_angle(axis, a)
                    * Transform::from_translation(-c)
            }
        };
        let v = values_of(&(step * base_t), pivot);
        self.texts_from_values(v);
        self.current = Some((pivot, v));
    }

    fn on_manip(&mut self, ev: ManipEvent) {
        let Some((pivot, now)) = self.current else {
            return;
        };
        match ev {
            ManipEvent::Begin {
                part: GizmoPart::Triad(p),
                ..
            } => self.drag_base = Some((p, now)),
            ManipEvent::Begin { .. } => {}
            ManipEvent::Drag { value, snap, .. } => {
                if let Some((part, base)) = self.drag_base {
                    self.apply_drag(pivot, part, base, value, snap);
                }
            }
            ManipEvent::End { value, snap, .. } => {
                if let (Some((part, base)), Some(v)) = (self.drag_base.take(), value) {
                    self.apply_drag(pivot, part, base, v, snap);
                }
            }
            ManipEvent::Cancel { .. } => {
                if let Some((_, base)) = self.drag_base.take() {
                    self.texts_from_values(base);
                }
            }
        }
    }

    /// The proxy key of the current target and radius.
    fn proxy_key(&self, env: &CmdEnv<'_>) -> Option<(ProxyKey, Target, f64)> {
        let (t, r) = (self.target(env)?, self.radius_value(env)?);
        let key = ProxyKey {
            body: t.body,
            mesh: Arc::as_ptr(&t.mesh) as usize,
            faces: t.faces.iter().map(|f| f.0).collect(),
            falloff: self.falloff,
            radius_bits: r.to_bits(),
        };
        Some((key, t, r))
    }

    /// Starts (or keeps) the job that builds the drag proxy for the current target.
    fn sync_proxy(&mut self, env: &CmdEnv<'_>) {
        let Some((key, t, r)) = self.proxy_key(env) else {
            return;
        };
        if let Some((k, mut job)) = self.proxy_job.take() {
            if k != key {
                job.cancel();
            } else {
                match job.try_take() {
                    Some(Ok(p)) => self.proxy = Some((k, p)),
                    Some(Err(_)) => self.proxy_failed = Some(k),
                    None => self.proxy_job = Some((k, job)),
                }
                return;
            }
        }
        if self.proxy.as_ref().is_some_and(|(k, _)| *k == key)
            || self.proxy_failed.as_ref() == Some(&key)
        {
            return;
        }
        let falloff = self.falloff.with_radius(r);
        let (mesh, faces) = (Arc::clone(&t.mesh), t.faces);
        let job = env.jobs.spawn_fn(
            "Soft move preview",
            SpawnOptions::default(),
            move |ctx: &JobCtx| {
                SoftPreview::build(&mesh, &faces, falloff, SOFT_PREVIEW_FACES, ctx).map(Arc::new)
            },
        );
        self.proxy_job = Some((key, job));
    }

    /// The proxy for the current target, if it is built.
    fn current_proxy(&self, env: &CmdEnv<'_>) -> Option<&Arc<SoftPreview>> {
        let (k, p) = self.proxy.as_ref()?;
        let (key, _, _) = self.proxy_key(env)?;
        (*k == key).then_some(p)
    }

    /// Draws the moved proxy region for the current values.
    fn draw_proxy(&mut self, out: &mut OverlayList, env: &CmdEnv<'_>) -> bool {
        let (Some(t), Some(v)) = (self.target(env), self.values(env)) else {
            return false;
        };
        let Some(p) = self.current_proxy(env).cloned() else {
            return false;
        };
        let xf = soft_move_transform(t.pivot, v);
        p.update(&xf, &mut self.moved);
        out.polygon(
            &self.moved,
            &p.mesh.tris,
            PREVIEW_FILL,
            DepthMode::Test,
            None,
        );
        let line = LineStyle {
            width_px: 1.5,
            color: PREVIEW_LINE,
            dash: None,
            depth: DepthMode::Test,
        };
        for e in &p.outline {
            out.polyline(
                &[self.moved[e[0] as usize], self.moved[e[1] as usize]],
                line,
                None,
            );
        }
        true
    }
}

/// The resolved pick.
struct Target {
    body: BodyId,
    mesh: Arc<IndexedMesh>,
    tris: Vec<u32>,
    faces: Vec<FaceId>,
    pivot: Point3,
}

impl Tool for SoftMoveTool {
    fn id(&self) -> CmdId {
        SOFT_MOVE_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        "Soft Move".into()
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        // Manipulators first (routing priority: manipulator → tool).
        if let Some(cam) = cx.camera().cloned() {
            let r = self.manips.input(ev, &cam);
            if r.changed {
                cx.app().request_repaint();
            }
            if let Some(e) = r.event {
                self.on_manip(e);
            }
            if r.result == InputResult::Consumed {
                return InputResult::Consumed;
            }
        }
        self.picker.input(ev, cx)
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        let (gizmo, built, dragging) = {
            let env = cx.env();
            self.sync_proxy(&env);
            let target = self.target(&env);
            // While a drag runs the fields follow it; otherwise the typed values rule.
            if self.drag_base.is_none() {
                self.current = target
                    .as_ref()
                    .map(|t| (t.pivot, self.values(&env).unwrap_or([0.0; 6])));
            }
            let gizmo = match (target, self.current) {
                (Some(t), Some((_, v))) => Some(GizmoPrim::Triad {
                    origin: soft_move_transform(t.pivot, v).transform_point3(t.pivot),
                    frame: Mat3::IDENTITY,
                    id: TRIAD_ID,
                    hot_part: None,
                }),
                _ => None,
            };
            let built = self
                .build(&env)
                .map(|(f, key)| (Self::add_command(&env, f), key));
            (gizmo, built, self.manips.dragging().is_some())
        };
        self.manips.set(gizmo.into_iter().collect());
        if dragging {
            // The drag shows the proxy overlay; the document preview waits for the release.
            if self.previewed.take().is_some() {
                cx.preview().clear();
            }
            cx.set_cursor(egui::CursorIcon::Grabbing);
        } else {
            if self.manips.hot().is_some() {
                cx.set_cursor(egui::CursorIcon::Grab);
            }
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
        if self.proxy_job.is_some() {
            cx.app()
                .request_repaint_after(std::time::Duration::from_millis(30));
        }
    }

    fn overlay(&mut self, out: &mut OverlayList, cx: &ToolCx<'_>) {
        if self.manips.dragging().is_some() {
            let env = cx.env();
            if self.draw_proxy(out, &env) {
                self.drag_frames += 1;
            }
        }
        if let Some(cam) = cx.camera() {
            self.manips.draw(out, cam);
        }
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let (params, prefs, target, ok, proxy_note) = {
            let env = cx.env();
            let target = self.target(&env).map(|t| (t.body, t.mesh, t.faces.len()));
            let ok = match self.build(&env) {
                Ok(_) => Enablement::Enabled,
                Err(why) => Enablement::Disabled(why),
            };
            let proxy_note = self.current_proxy(&env).and_then(|p| {
                p.decimated.then(|| {
                    format!(
                        "Drag preview on a proxy of {} of the {} moving faces.",
                        p.mesh.face_count(),
                        p.region_faces
                    )
                })
            });
            (
                env.design.params().clone(),
                env.design.meta().default_units.clone(),
                target,
                ok,
                proxy_note,
            )
        };
        if let Some((b, m, _)) = &target
            && self.fitted != Some(*b)
        {
            self.fitted = Some(*b);
            // Default radius: 10 % of the body's size.
            let r = (m.aabb().diagonal() * 0.1).max(0.01);
            let r = (r * 100.0).round() / 100.0;
            self.radius = manip::field_text(r, Dimension::LENGTH, &prefs);
        }
        let action = DialogFrame::new("Soft Move")
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                SelectionField::new(
                    "Faces",
                    &mut self.faces,
                    EntityFilter::FACE,
                    &mut self.faces_active,
                )
                .limits(1, None)
                .mirror(cx.selection_mut())
                .show(ui);
                if let Some((b, _, n)) = &target {
                    ui.weak(format!(
                        "Body {}: {n} faces move with the triad (whole face groups)",
                        body_label(*b)
                    ));
                }
                for (i, (label, dim)) in FIELDS.iter().enumerate() {
                    ExprInput::new(&mut self.texts[i], *dim, &params, &prefs)
                        .label(label)
                        .id_salt(("mesh_soft_move", *label))
                        .show(ui);
                }
                let options: Vec<(FalloffKind, &str)> =
                    FalloffKind::ALL.iter().map(|k| (*k, k.label())).collect();
                ChoiceField::new("Falloff", &mut self.falloff, &options).show(ui);
                if self.falloff != FalloffKind::None {
                    ExprInput::new(&mut self.radius, Dimension::LENGTH, &params, &prefs)
                        .limits(crate::widgets::ScrubLimits::at_least(0.001))
                        .label("Radius")
                        .id_salt(("mesh_soft_move", "Radius"))
                        .show(ui);
                    ui.weak("Keep the move under half the radius to avoid folds.");
                }
                toggle(ui, "Create new body", &mut self.new_body);
                if let Some(n) = &proxy_note {
                    ui.weak(n.as_str());
                }
            });
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::FACE
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(
            "Soft Move: pick faces, drag the triad or type the move, then OK (Enter) or Esc".into(),
        )
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        if let Some((_, j)) = self.proxy_job.take() {
            j.cancel();
        }
        self.manips.reset();
        if reason != FinishReason::Commit {
            return None;
        }
        let env = cx.env();
        let (feature, _) = self.build(&env).ok()?;
        Some(CommitBatch {
            label: "Mesh Soft Move".to_owned(),
            commands: vec![Self::add_command(&env, feature)],
        })
    }
}
