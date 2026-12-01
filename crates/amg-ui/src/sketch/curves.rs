//! The UI-18 curve tools on the S03 SK-08 entities: Fit Point Spline, Control Point Spline and
//! Conic Curve (Fusion's SKETCH ▸ Create ▸ Spline / Conic Curve).
//!
//! - **Fit Point Spline**: every click adds a fit point the curve passes through. Enter
//!   finishes; clicking the first point again closes the spline (its ends are joined by a
//!   `Coincident`). `Sketch::add_spline_fit` (natural ends).
//! - **Control Point Spline**: every click adds a pole of the control polygon (drawn dashed).
//!   Enter finishes, clicking the first pole closes it. Degree 3 or 5 in the tool dialog
//!   (Fusion's choice); with fewer poles than `degree + 1` the degree drops to `poles - 1`.
//!   `Sketch::add_spline`.
//! - **Conic Curve**: start point, end point, then the apex (the shoulder the tangents at the
//!   ends meet in); the Rho value (0 < rho < 1: ellipse below 0.5, parabola at 0.5, hyperbola
//!   above) is set in the tool dialog. `Sketch::add_conic`.
//!
//! Every pick is inferred like the other creation tools (snaps, Ctrl suppresses); a snap onto
//! existing geometry adds its constraint to the new curve's point (after the SK-04 check). The
//! curve is previewed with the cursor as the next point. One undo entry per curve; the tool
//! stays active for the next one. Esc drops the picks, then leaves the tool.

use std::borrow::Cow;

use amg_core::Point2;
use amg_render::{DepthMode, LabelStyle, LineStyle, OverlayList, PointStyle};
use amg_sketch::{
    ConstraintKind, EditResult, EntityId, EntityKind, Sketch, SketchError, SplineDef,
};

use super::infer::{InferInput, Inference, SNAP_RADIUS_PT, infer};
use super::session::{Inferred, with_session};
use super::shapes::{Pick, ToolDef};
use super::tools::{Cached, cursor_on, mark_construction, mods_ctrl, nice_step};
use super::view::{self, colors};
use crate::app::CommitBatch;
use crate::command::CmdId;
use crate::icons::cmd;
use crate::input::ViewportEvent;
use crate::select::EntityFilter;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};

/// A UI-18 curve tool.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum CurveKind {
    /// Cubic spline through clicked fit points.
    FitSpline,
    /// B-spline on a clicked control polygon.
    ControlSpline,
    /// Rational quadratic (conic) from start, end, apex and rho.
    Conic,
}

/// Options of the curve tools (the tool dialog).
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct CurveOptions {
    /// Control point spline degree (3 or 5, as in Fusion).
    pub degree: u8,
    /// Conic rho, `0 < rho < 1`.
    pub rho: f64,
}

impl Default for CurveOptions {
    fn default() -> Self {
        CurveOptions {
            degree: 3,
            rho: 0.5,
        }
    }
}

impl CurveKind {
    /// Every tool, in menu order.
    pub const ALL: [CurveKind; 3] = [
        CurveKind::FitSpline,
        CurveKind::ControlSpline,
        CurveKind::Conic,
    ];

    /// The command data.
    pub fn def(self) -> &'static ToolDef {
        match self {
            CurveKind::FitSpline => &ToolDef {
                id: CmdId("sketch.spline_fit"),
                label: "Fit Point Spline",
                tooltip: "Draw a smooth spline through the points you click; Enter finishes, \
                          clicking the first point closes it",
                icon: cmd::SKETCH_SPLINE_FIT,
                keywords: &["sketch", "spline", "fit", "curve", "smooth", "interpolate"],
                shortcut: None,
                pinned: false,
            },
            CurveKind::ControlSpline => &ToolDef {
                id: CmdId("sketch.spline_control"),
                label: "Control Point Spline",
                tooltip: "Draw a B-spline from the control points you click; Enter finishes, \
                          clicking the first point closes it",
                icon: cmd::SKETCH_SPLINE_CONTROL,
                keywords: &["sketch", "spline", "control", "nurbs", "b-spline", "curve"],
                shortcut: None,
                pinned: false,
            },
            CurveKind::Conic => &ToolDef {
                id: CmdId("sketch.conic"),
                label: "Conic Curve",
                tooltip: "Draw a conic curve: start point, end point, then the apex; the Rho \
                          value sets its shape",
                icon: cmd::SKETCH_CONIC,
                keywords: &["sketch", "conic", "rho", "parabola", "hyperbola", "curve"],
                shortcut: None,
                pinned: false,
            },
        }
    }

    /// The tool of a command id.
    pub fn from_id(id: CmdId) -> Option<CurveKind> {
        Self::ALL.into_iter().find(|k| k.def().id == id)
    }

    /// Fewest picks for a curve (Enter finishes a spline from here; a conic takes exactly 3).
    pub fn min_picks(self) -> usize {
        match self {
            CurveKind::FitSpline | CurveKind::ControlSpline => 2,
            CurveKind::Conic => 3,
        }
    }

    fn step_hint(self, stage: usize) -> &'static str {
        match (self, stage) {
            (CurveKind::Conic, 0) => "click the start point",
            (CurveKind::Conic, 1) => "click the end point",
            (CurveKind::Conic, _) => "click the apex",
            (CurveKind::FitSpline, 0 | 1) => "click fit points",
            (CurveKind::ControlSpline, 0 | 1) => "click control points",
            (_, _) => "click the next point, Enter to finish, the first point to close",
        }
    }
}

/// Adds the curve of `kind` through `pts` to `sk` (picks in tool order; a conic is start, end,
/// apex). Returns the curve entity.
///
/// # Errors
/// Too few points, degenerate or non-finite input ([`SketchError`]).
pub fn build_curve(
    kind: CurveKind,
    sk: &mut Sketch,
    pts: &[Point2],
    opts: CurveOptions,
) -> Result<EntityId, SketchError> {
    if pts.len() < kind.min_picks() {
        return Err(SketchError::Degenerate("too few points for the curve"));
    }
    match kind {
        CurveKind::FitSpline => sk.add_spline_fit(pts, None, None),
        CurveKind::ControlSpline => {
            let degree = usize::from(opts.degree.max(1)).min(pts.len() - 1);
            sk.add_spline(degree, pts, None, None)
        }
        CurveKind::Conic => sk.add_conic(pts[0], pts[2], pts[1], opts.rho),
    }
}

/// The point entities of `curve` in pick order (fit points / poles; conic start, end, apex).
pub fn pick_points(s: &Sketch, curve: EntityId) -> Vec<EntityId> {
    match s.entity(curve).map(|e| &e.kind) {
        Some(EntityKind::Spline(SplineDef::Fit { points, .. })) => points.clone(),
        Some(EntityKind::Spline(SplineDef::Control { poles, .. })) => poles.clone(),
        Some(EntityKind::Conic {
            start, end, apex, ..
        }) => vec![*start, *end, *apex],
        _ => Vec::new(),
    }
}

/// The constraints a committed curve gets from its picks: each snapped pick's inferred
/// constraint on its point (checked first) and, for a closed spline, a `Coincident` of its ends.
fn follow_ups(picks: &[Pick], closed: bool, curve: EntityId, s: &Sketch) -> Inferred {
    let points = pick_points(s, curve);
    let mut out = Inferred::default();
    let n = picks.len();
    for (i, (pick, &p)) in picks.iter().zip(&points).enumerate() {
        // The closing pick sits on the first point; the Coincident below joins them.
        if closed && i + 1 == n {
            continue;
        }
        out.checked.extend(pick.inference.constraints(p, None));
    }
    if closed && let (Some(&a), Some(&b)) = (points.first(), points.last()) {
        out.checked.push(ConstraintKind::Coincident { a, b });
    }
    out
}

/// A spline or conic tool (see the [module docs](self)).
#[derive(Debug)]
pub struct CurveTool {
    kind: CurveKind,
    cache: Cached,
    picks: Vec<Pick>,
    cursor: Option<Pick>,
    mmpp: f64,
    ctrl: bool,
    options: CurveOptions,
    problem: Option<String>,
    curves: u32,
}

impl CurveTool {
    /// A new tool of `kind`.
    pub fn new(kind: CurveKind, _init: &ToolInit<'_>) -> CurveTool {
        CurveTool {
            kind,
            cache: Cached::default(),
            picks: Vec::new(),
            cursor: None,
            mmpp: 1.0,
            ctrl: false,
            options: CurveOptions::default(),
            problem: None,
            curves: 0,
        }
    }

    /// The tool kind.
    pub fn kind(&self) -> CurveKind {
        self.kind
    }

    /// The tool options (dialog values).
    pub fn options_mut(&mut self) -> &mut CurveOptions {
        &mut self.options
    }

    /// Picks placed for the current curve.
    pub fn picks(&self) -> usize {
        self.picks.len()
    }

    /// Curves committed since the tool started.
    pub fn curves(&self) -> u32 {
        self.curves
    }

    fn reset(&mut self) {
        self.picks.clear();
        self.problem = None;
    }

    fn infer_at(&self, sketch: &Sketch, p: Point2) -> Inference {
        let grid = self.cache.grid.then(|| nice_step(self.mmpp * 20.0));
        infer(
            sketch,
            p,
            &InferInput {
                anchor: None,
                radius: self.mmpp * SNAP_RADIUS_PT,
                suppress: self.ctrl,
                grid,
                exclude: &[],
            },
        )
    }

    fn update_cursor(&mut self, cx: &mut ToolCx<'_>, ray: &amg_core::Ray3) {
        let (Some(plane), Some(sketch)) = (self.cache.plane, self.cache.sketch.clone()) else {
            return;
        };
        let Some((p, mmpp)) = cursor_on(&plane, cx.camera(), ray) else {
            return;
        };
        self.mmpp = mmpp;
        let inference = self.infer_at(&sketch, p);
        self.cursor = Some(Pick {
            at: inference.point,
            inference,
            ..Pick::default()
        });
    }

    /// Whether a click at `p` closes the spline (on its first point, with enough picks).
    fn closes(&self, p: Point2) -> bool {
        let need = match self.kind {
            CurveKind::FitSpline => 3,
            CurveKind::ControlSpline => 3,
            CurveKind::Conic => return false,
        };
        self.picks.len() >= need
            && self
                .picks
                .first()
                .is_some_and(|f| f.at.distance(p) <= self.mmpp * SNAP_RADIUS_PT)
    }

    fn click(&mut self, cx: &mut ToolCx<'_>, pick: Pick) {
        if self.closes(pick.at) {
            let first = self.picks[0].at;
            self.picks.push(Pick::at(first));
            self.commit(cx, true);
            return;
        }
        let repeated = self
            .picks
            .last()
            .is_some_and(|q| q.at.distance(pick.at) <= 1e-9 * self.mmpp.max(1.0));
        if repeated {
            return;
        }
        self.problem = None;
        self.picks.push(pick);
        if self.kind == CurveKind::Conic && self.picks.len() == 3 {
            self.commit(cx, false);
        }
    }

    /// Commits the curve of the current picks (one undo entry).
    fn commit(&mut self, cx: &mut ToolCx<'_>, closed: bool) {
        let (kind, opts, picks) = (self.kind, self.options, self.picks.clone());
        let pts: Vec<Point2> = picks.iter().map(|p| p.at).collect();
        let res = with_session(cx.app(), |s, app| {
            let construction = s.construction;
            s.commit_op(
                app,
                kind.def().label,
                |f| {
                    f.edit_sketch(|sk| {
                        let curve = build_curve(kind, sk, &pts, opts)?;
                        if construction {
                            mark_construction(sk, &[curve])?;
                        }
                        let mut created = pick_points(sk, curve);
                        created.push(curve);
                        Ok(EditResult {
                            created,
                            ..EditResult::default()
                        })
                    })
                },
                |res, sk| match res.created.last() {
                    Some(&curve) => follow_ups(&picks, closed, curve, sk),
                    None => Inferred::default(),
                },
            )
        });
        match res {
            Some(Ok(_)) => {
                self.curves += 1;
                self.reset();
                self.cursor = None;
            }
            Some(Err(e)) => {
                if closed {
                    self.picks.pop();
                }
                self.problem = Some(e.to_string());
            }
            None => {}
        }
    }

    fn mirror(&self, cx: &mut ToolCx<'_>) {
        let inf = self.cursor.as_ref().map(|c| c.inference.clone());
        with_session(cx.app(), |s, _| s.inference = inf);
    }

    fn handle(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        self.ctrl = match ev {
            ViewportEvent::Press { mods, .. }
            | ViewportEvent::Release { mods, .. }
            | ViewportEvent::Click { mods, .. }
            | ViewportEvent::Drag { mods, .. }
            | ViewportEvent::DragStart { mods, .. }
            | ViewportEvent::Key { mods, .. } => mods_ctrl(*mods),
            _ => mods_ctrl(cx.modifiers()),
        };
        match ev {
            ViewportEvent::Hover { ray, .. } => {
                self.update_cursor(cx, ray);
                InputResult::Consumed
            }
            ViewportEvent::Click {
                button: egui::PointerButton::Primary,
                ray,
                ..
            } => {
                if self.cache.busy {
                    return InputResult::Consumed;
                }
                self.update_cursor(cx, ray);
                if let Some(pick) = self.cursor.clone() {
                    self.click(cx, pick);
                }
                InputResult::Consumed
            }
            ViewportEvent::Key {
                key, pressed: true, ..
            } => match key {
                egui::Key::Enter if self.kind != CurveKind::Conic => {
                    if self.picks.len() >= self.kind.min_picks() && !self.cache.busy {
                        self.commit(cx, false);
                    }
                    InputResult::Consumed
                }
                egui::Key::Backspace if !self.picks.is_empty() => {
                    self.picks.pop();
                    InputResult::Consumed
                }
                egui::Key::Escape if !self.picks.is_empty() => {
                    self.reset();
                    InputResult::Consumed
                }
                _ => InputResult::Ignored,
            },
            _ => InputResult::Ignored,
        }
    }

    /// The curve as it would be committed with the cursor as the next point.
    fn preview(&self, cursor: &Pick) -> Option<(Sketch, EntityId)> {
        let display = self.cache.sketch.as_ref()?;
        let mut pts: Vec<Point2> = self.picks.iter().map(|p| p.at).collect();
        let closing = self.closes(cursor.at);
        pts.push(if closing { pts[0] } else { cursor.at });
        let mut scratch = Sketch::new(*display.plane());
        let id = build_curve(self.kind, &mut scratch, &pts, self.options).ok()?;
        Some((scratch, id))
    }
}

impl Tool for CurveTool {
    fn id(&self) -> CmdId {
        self.kind.def().id
    }

    fn label(&self) -> Cow<'static, str> {
        self.kind.def().label.into()
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::NONE
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        with_session(cx.app(), |s, _| {
            s.selected.clear();
            s.hovered = None;
        });
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        let construction = if self.cache.construction {
            " · construction"
        } else {
            ""
        };
        let problem = self
            .problem
            .as_ref()
            .map(|p| format!(" · {p}"))
            .unwrap_or_default();
        Some(
            format!(
                "{} · {}: {} (Ctrl: no inference){construction}{problem}",
                self.cache.dof_text(),
                self.kind.def().label,
                self.kind.step_hint(self.picks.len()),
            )
            .into(),
        )
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        if !self.cache.refresh(cx) {
            cx.request_finish(FinishReason::Cancel);
            return;
        }
        self.mirror(cx);
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        let r = self.handle(ev, cx);
        self.mirror(cx);
        r
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, _cx: &mut ToolCx<'_>) -> bool {
        match self.kind {
            CurveKind::FitSpline => false,
            CurveKind::ControlSpline => {
                ui.horizontal(|ui| {
                    ui.label("Degree");
                    ui.radio_value(&mut self.options.degree, 3, "3");
                    ui.radio_value(&mut self.options.degree, 5, "5");
                });
                true
            }
            CurveKind::Conic => {
                ui.horizontal(|ui| {
                    ui.label("Rho");
                    crate::widgets::NumberField::new(&mut self.options.rho)
                        .range(0.01..=0.99)
                        .max_decimals(3)
                        .show(ui);
                });
                true
            }
        }
    }

    fn overlay(&mut self, out: &mut OverlayList, _cx: &ToolCx<'_>) {
        let (Some(plane), Some(cursor)) = (self.cache.plane, &self.cursor) else {
            return;
        };
        let preview = LineStyle {
            width_px: view::CURVE_PX,
            color: colors::PREVIEW,
            dash: self.cache.construction.then_some((6.0, 4.0)),
            depth: DepthMode::AlwaysOnTop,
        };
        let polygon = LineStyle {
            width_px: 1.0,
            color: colors::PREVIEW,
            dash: Some((4.0, 4.0)),
            depth: DepthMode::AlwaysOnTop,
        };
        let mut pts: Vec<Point2> = self.picks.iter().map(|p| p.at).collect();
        pts.push(cursor.at);
        match self.preview(cursor) {
            Some((scratch, id)) => {
                if let Some(c) = scratch.curve(id) {
                    view::polyline(out, &plane, &view::sample(&c), preview);
                }
                // The control polygon (spline) or the tangent lines to the apex (conic).
                match self.kind {
                    CurveKind::ControlSpline => view::polyline(out, &plane, &pts, polygon),
                    CurveKind::Conic => {
                        view::polyline(out, &plane, &[pts[0], pts[2], pts[1]], polygon);
                    }
                    CurveKind::FitSpline => {}
                }
            }
            None if !self.picks.is_empty() => view::polyline(out, &plane, &pts, polygon),
            None => {}
        }
        let world: Vec<_> = pts.iter().map(|p| plane.to_world(*p)).collect();
        out.points(
            &world,
            PointStyle {
                size_px: view::POINT_PX,
                color: colors::PREVIEW,
                depth: DepthMode::AlwaysOnTop,
            },
            None,
        );
        if let Some(g) = cursor.inference.glyph() {
            out.label(
                plane.to_world(cursor.at),
                g,
                LabelStyle {
                    size_pt: 11.0,
                    color: colors::INFER,
                    offset_px: [18.0, -16.0],
                    background: Some(colors::LABEL_BG),
                },
            );
        }
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, _reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        with_session(cx.app(), |s, _| {
            s.inference = None;
            s.hovered = None;
        });
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use amg_core::Plane;

    fn pts() -> Vec<Point2> {
        vec![
            Point2::new(0.0, 0.0),
            Point2::new(10.0, 8.0),
            Point2::new(20.0, 0.0),
            Point2::new(30.0, 6.0),
        ]
    }

    #[test]
    fn commands_are_unique_and_found_by_id() {
        let mut ids = std::collections::BTreeSet::new();
        for k in CurveKind::ALL {
            assert!(ids.insert(k.def().id.0), "{k:?}");
            assert_eq!(CurveKind::from_id(k.def().id), Some(k));
        }
    }

    #[test]
    fn builders_follow_the_picks() {
        let o = CurveOptions::default();
        let mut s = Sketch::new(Plane::XY);
        let fit = build_curve(CurveKind::FitSpline, &mut s, &pts(), o).unwrap();
        let got: Vec<Point2> = pick_points(&s, fit)
            .iter()
            .map(|p| s.point(*p).unwrap())
            .collect();
        assert_eq!(got, pts());
        let ctl = build_curve(CurveKind::ControlSpline, &mut s, &pts()[..3], o).unwrap();
        // Three poles: the degree drops to 2.
        assert!(matches!(
            s.entity(ctl).unwrap().kind,
            EntityKind::Spline(SplineDef::Control { degree: 2, .. })
        ));
        let conic = build_curve(CurveKind::Conic, &mut s, &pts()[..3], o).unwrap();
        let p = pick_points(&s, conic);
        assert_eq!(s.point(p[0]), Some(pts()[0]));
        assert_eq!(s.point(p[1]), Some(pts()[1]));
        assert_eq!(s.point(p[2]), Some(pts()[2]));
        assert!(build_curve(CurveKind::Conic, &mut s, &pts()[..2], o).is_err());
        assert!(build_curve(CurveKind::FitSpline, &mut s, &pts()[..1], o).is_err());
    }
}
