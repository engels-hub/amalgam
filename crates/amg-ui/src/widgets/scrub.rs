//! Drag-to-change ("scrubbing") for number fields (UI-26).
//!
//! A horizontal drag on a field changes its value in steps: [`scrub_step`] picks the step from
//! the unit and the magnitude of the value at the start of the drag, `Shift` makes it ten times
//! finer and `Ctrl` ten times coarser, and every [`POINTS_PER_STEP`] points of pointer travel
//! are one step. A plain click still edits the text.
//!
//! [`ExprInput`](super::ExprInput) uses this for expression fields, [`NumberText`] for text
//! fields holding a bare number, and [`NumberField`] gives egui's drag widget the same steps
//! and modifiers.

use amg_core::{Dimension, Quantity, Unit};
use amg_doc::expr;
use egui::{Id, Modifiers, Pos2, Response, Sense};

/// Pointer travel for one step, points.
pub const POINTS_PER_STEP: f32 = 4.0;

/// The finest magnitude-derived step, in the display unit (counts and angles step by 1).
const FINEST_STEP: f64 = 0.001;

/// The values a drag may reach, in canonical units (mm, rad). Typed text is not limited by
/// this.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct ScrubLimits {
    /// Smallest value.
    pub min: f64,
    /// Largest value.
    pub max: f64,
    /// Whole numbers only (a count).
    pub integer: bool,
}

impl Default for ScrubLimits {
    fn default() -> Self {
        ScrubLimits {
            min: f64::NEG_INFINITY,
            max: f64::INFINITY,
            integer: false,
        }
    }
}

impl ScrubLimits {
    /// Values of at least `min`.
    pub fn at_least(min: f64) -> ScrubLimits {
        ScrubLimits {
            min,
            ..ScrubLimits::default()
        }
    }

    /// Values in `min ..= max`.
    pub fn range(min: f64, max: f64) -> ScrubLimits {
        ScrubLimits {
            min,
            max: max.max(min),
            integer: false,
        }
    }

    /// Whole numbers only.
    #[must_use]
    pub fn integer(mut self) -> ScrubLimits {
        self.integer = true;
        self
    }

    fn clamp(self, v: f64) -> f64 {
        v.max(self.min).min(self.max)
    }

    /// The limits in `unit` (they are given in canonical units).
    fn in_unit(self, dim: Dimension, unit: Option<Unit>) -> ScrubLimits {
        let conv = |v: f64| match unit {
            Some(u) if v.is_finite() => Quantity::new(v, dim).in_unit(u).unwrap_or(v),
            _ => v,
        };
        // Converting adds rounding noise (π rad is not exactly 180 deg).
        ScrubLimits {
            min: round_noise(conv(self.min)),
            max: round_noise(conv(self.max)),
            integer: self.integer,
        }
    }
}

/// One step of a drag that starts at `value` (in the display unit) of dimension `dim`: 1 for
/// counts and angles; otherwise a tenth of the value's decade (`10 mm` → 1, `5 mm` → 0.1,
/// `0.5` → 0.01), no finer than 0.001, and 1 at zero.
pub fn scrub_step(dim: Dimension, value: f64, integer: bool) -> f64 {
    if integer || dim == Dimension::ANGLE {
        return 1.0;
    }
    let a = value.abs();
    if a == 0.0 || !a.is_finite() {
        return 1.0;
    }
    // `a` is finite and positive, so the exponent is small.
    10f64.powf(a.log10().floor() - 1.0).max(FINEST_STEP)
}

/// The step factor of the held modifiers: `Shift` 0.1, `Ctrl` 10, both or neither 1.
pub fn modifier_factor(mods: Modifiers) -> f64 {
    let coarse = mods.ctrl || mods.command;
    match (mods.shift, coarse) {
        (true, false) => 0.1,
        (false, true) => 10.0,
        _ => 1.0,
    }
}

/// Removes the rounding noise of repeated decimal steps and unit conversions.
fn round_noise(v: f64) -> f64 {
    if !v.is_finite() || v.abs() >= 1e9 {
        return v;
    }
    (v * 1e9).round() / 1e9
}

/// The value of a drag in progress, in display units.
#[derive(Copy, Clone, Debug)]
struct Scrub {
    /// Value and pointer offset the steps count from (moved when the modifiers change or a
    /// limit is hit, so neither makes the value jump or stick).
    anchor: f64,
    anchor_x: f32,
    factor: f64,
    step: f64,
    value: f64,
    limits: ScrubLimits,
}

impl Scrub {
    fn new(dim: Dimension, start: f64, limits: ScrubLimits) -> Scrub {
        Scrub {
            anchor: start,
            anchor_x: 0.0,
            factor: 1.0,
            step: scrub_step(dim, start, limits.integer),
            value: start,
            limits,
        }
    }

    /// The value with the pointer `dx` points right of where it went down.
    fn update(&mut self, dx: f32, mods: Modifiers) -> f64 {
        let factor = modifier_factor(mods);
        if (factor - self.factor).abs() > f64::EPSILON {
            // The first frame counts the whole travel with the modifiers held.
            if (self.value - self.anchor).abs() > 0.0 {
                self.anchor = self.value;
                self.anchor_x = dx;
            }
            self.factor = factor;
        }
        let mut step = self.step * factor;
        if self.limits.integer {
            step = step.max(1.0);
        }
        let n = f64::from(((dx - self.anchor_x) / POINTS_PER_STEP).trunc());
        if n == 0.0 {
            self.value = self.anchor;
            return self.value;
        }
        let mut raw = self.anchor + n * step;
        if self.limits.integer {
            raw = raw.round();
        }
        let clamped = self.limits.clamp(round_noise(raw));
        if (clamped - round_noise(raw)).abs() > 0.0 {
            self.anchor = clamped;
            self.anchor_x = dx;
        }
        self.value = clamped;
        clamped
    }
}

/// The text of a value in `unit` (`12.5 mm`; the bare number without one), at most six
/// decimals.
fn value_text(v: f64, unit: Option<Unit>) -> Option<String> {
    match unit {
        Some(u) => expr::format_value(Quantity::from_unit(v, u), u, 6).ok(),
        None => {
            let t = format!("{v:.6}");
            let t = t.trim_end_matches('0').trim_end_matches('.');
            Some(if t == "-0" { "0" } else { t }.to_owned())
        }
    }
}

/// What a field's text is worth when a drag starts on it.
#[derive(Copy, Clone, Debug)]
pub(crate) struct ScrubStart {
    pub(crate) dim: Dimension,
    /// The unit the drag steps and writes in (`None`: a bare number).
    pub(crate) unit: Option<Unit>,
    /// The value in `unit`.
    pub(crate) value: f64,
    /// The text is not a plain number: replacing it needs a confirmation.
    pub(crate) expression: bool,
}

/// A drag on a text field, kept in egui memory between frames.
#[derive(Clone, Debug)]
pub(crate) struct Gesture {
    /// Pointer x where the button went down.
    origin_x: f32,
    /// The text before the drag.
    pub(crate) start_text: String,
    start: ScrubStart,
    scrub: Scrub,
    /// The pointer travelled far enough to step (else the release counts as a click).
    moved: bool,
    /// `Esc` ended the drag; the release does nothing.
    pub(crate) cancelled: bool,
}

impl Gesture {
    pub(crate) fn new(
        origin_x: f32,
        text: &str,
        start: ScrubStart,
        limits: ScrubLimits,
    ) -> Gesture {
        let limits = limits.in_unit(start.dim, start.unit);
        Gesture {
            origin_x,
            start_text: text.to_owned(),
            start,
            scrub: Scrub::new(start.dim, start.value, limits),
            moved: false,
            cancelled: false,
        }
    }

    pub(crate) fn update(&mut self, pointer_x: f32, mods: Modifiers) {
        let dx = pointer_x - self.origin_x;
        self.moved |= dx.abs() >= POINTS_PER_STEP;
        self.scrub.update(dx, mods);
    }

    /// The text the drag gives now; `None` while the value is the starting one (the text
    /// stays as typed).
    pub(crate) fn text(&self) -> Option<String> {
        if (self.scrub.value - self.start.value).abs() <= 1e-12 {
            return None;
        }
        value_text(self.scrub.value, self.start.unit)
    }

    pub(crate) fn expression(&self) -> bool {
        self.start.expression
    }

    /// Whether the release should open the text for editing instead.
    pub(crate) fn is_click(&self) -> bool {
        !self.moved && !self.cancelled
    }
}

/// The pointer surface over an unfocused text field: it takes the drag that would otherwise
/// select text. It never takes keyboard focus and has no accessibility node of its own.
pub(crate) fn surface(ui: &mut egui::Ui, field: &Response, id: Id) -> Response {
    ui.interact(field.rect, id.with("scrub"), Sense::CLICK | Sense::DRAG)
}

/// Focuses a text field after a click on its [`surface`], with the cursor at the click.
pub(crate) fn edit_at(
    ctx: &egui::Context,
    id: Id,
    galley: &egui::Galley,
    galley_pos: Pos2,
    pointer: Option<Pos2>,
) {
    ctx.memory_mut(|m| m.request_focus(id));
    let cursor = match pointer {
        Some(p) => galley.cursor_from_pos(p - galley_pos),
        None => galley.end(),
    };
    let mut st = egui::text_edit::TextEditState::load(ctx, id).unwrap_or_default();
    st.cursor
        .set_char_range(Some(egui::text::CCursorRange::one(cursor)));
    st.store(ctx, id);
}

fn active_id() -> Id {
    Id::new("amg_scrub_active")
}

/// Marks that a drag or its confirmation owns `Esc` this frame.
pub(crate) fn mark_active(ctx: &egui::Context) {
    let pass = ctx.cumulative_pass_nr();
    ctx.data_mut(|d| d.insert_temp(active_id(), pass));
}

/// Whether a field drag (or its confirmation) was drawn in the last frame, so `Esc` belongs
/// to it and not to the active tool.
pub(crate) fn is_active(ctx: &egui::Context) -> bool {
    let now = ctx.cumulative_pass_nr();
    ctx.data(|d| d.get_temp::<u64>(active_id()))
        .is_some_and(|p| now.saturating_sub(p) <= 1)
}

/// egui's drag widget (drag or click to type) with the shared steps: [`scrub_step`] per
/// [`POINTS_PER_STEP`] points, `Shift` finer, `Ctrl` coarser, clamped to its range.
#[must_use = "call `show`"]
pub struct NumberField<'a, N> {
    value: &'a mut N,
    dim: Dimension,
    range: Option<std::ops::RangeInclusive<N>>,
    suffix: &'a str,
    max_decimals: Option<usize>,
}

impl<N> std::fmt::Debug for NumberField<'_, N> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NumberField")
            .field("dim", &self.dim)
            .field("suffix", &self.suffix)
            .finish_non_exhaustive()
    }
}

impl<'a, N: egui::emath::Numeric> NumberField<'a, N> {
    /// A field editing `value` as a dimensionless number (or a count, for integer types).
    pub fn new(value: &'a mut N) -> Self {
        NumberField {
            value,
            dim: Dimension::NONE,
            range: None,
            suffix: "",
            max_decimals: None,
        }
    }

    /// What the number measures (angles step by 1 of the shown unit, degrees).
    pub fn dimension(mut self, dim: Dimension) -> Self {
        self.dim = dim;
        self
    }

    /// Clamp to `range`.
    pub fn range(mut self, range: std::ops::RangeInclusive<N>) -> Self {
        self.range = Some(range);
        self
    }

    /// Text after the number (`" mm"`).
    pub fn suffix(mut self, suffix: &'a str) -> Self {
        self.suffix = suffix;
        self
    }

    /// Most decimals shown.
    pub fn max_decimals(mut self, n: usize) -> Self {
        self.max_decimals = Some(n);
        self
    }

    /// Draws the field.
    pub fn show(self, ui: &mut egui::Ui) -> Response {
        let NumberField {
            value,
            dim,
            range,
            suffix,
            max_decimals,
        } = self;
        // The step stays that of the value at the start of the drag.
        let id = ui.next_auto_id();
        let key = id.with("amg_scrub_start");
        let current = value.to_f64();
        let start = if ui.ctx().is_being_dragged(id) {
            ui.data(|d| d.get_temp::<f64>(key)).unwrap_or(current)
        } else {
            ui.data_mut(|d| d.insert_temp(key, current));
            current
        };
        let step = scrub_step(dim, start, N::INTEGRAL);
        // egui applies the `Shift` factor itself.
        let coarse = ui.input(|i| modifier_factor(i.modifiers)).max(1.0);
        let mut w = egui::DragValue::new(value)
            .speed(step * coarse / f64::from(POINTS_PER_STEP))
            .suffix(suffix);
        if let Some(r) = range {
            w = w.range(r);
        }
        if let Some(n) = max_decimals {
            w = w.max_decimals(n);
        }
        ui.add(w)
    }
}

/// A text field holding a bare number that can also be dragged (hand-built forms that keep
/// the typed text). Text that is not a number is left alone.
#[derive(Debug)]
#[must_use = "call `show`"]
pub struct NumberText<'a> {
    text: &'a mut String,
    dim: Dimension,
    limits: ScrubLimits,
    width: f32,
}

impl<'a> NumberText<'a> {
    /// A field editing `text`.
    pub fn new(text: &'a mut String) -> Self {
        NumberText {
            text,
            dim: Dimension::NONE,
            limits: ScrubLimits::default(),
            width: 90.0,
        }
    }

    /// What the number measures (the dimension chooses the step).
    pub fn dimension(mut self, dim: Dimension) -> Self {
        self.dim = dim;
        self
    }

    /// The values a drag may reach.
    pub fn limits(mut self, limits: ScrubLimits) -> Self {
        self.limits = limits;
        self
    }

    /// Width of the text field, points (default 90).
    pub fn desired_width(mut self, width: f32) -> Self {
        self.width = width;
        self
    }

    /// Draws the field; `changed()` after typing or a drag step.
    pub fn show(self, ui: &mut egui::Ui) -> Response {
        let NumberText {
            text,
            dim,
            limits,
            width,
        } = self;
        let id = ui.next_auto_id();
        ui.skip_ahead_auto_ids(1);
        let focused = ui.memory(|m| m.has_focus(id));
        let before = text.clone();
        // UI-25: at least the 24 pt target height.
        let out = crate::theme::singleline(text)
            .id(id)
            .desired_width(width)
            .show(ui);
        let mut response = out.response.response;
        let state = id.with("gesture");
        let mut gesture: Option<Gesture> = ui.data(|d| d.get_temp(state));
        if (!focused || gesture.is_some()) && ui.is_enabled() {
            let s = surface(ui, &response, id);
            let number = text.trim().parse::<f64>().ok().filter(|v| v.is_finite());
            if s.drag_started_by(egui::PointerButton::Primary)
                && let Some(value) = number
                && let Some(origin) = ui.input(|i| i.pointer.press_origin())
            {
                let start = ScrubStart {
                    dim,
                    unit: None,
                    value,
                    expression: false,
                };
                gesture = Some(Gesture::new(origin.x, text, start, limits));
            }
            let mut click = s.clicked();
            if let Some(g) = &mut gesture {
                mark_active(ui.ctx());
                if ui.input_mut(|i| i.consume_key(Modifiers::NONE, egui::Key::Escape)) {
                    g.cancelled = true;
                    text.clone_from(&g.start_text);
                }
                if !g.cancelled {
                    if let Some(p) = s.interact_pointer_pos() {
                        g.update(p.x, ui.input(|i| i.modifiers));
                    }
                    *text = g.text().unwrap_or_else(|| g.start_text.clone());
                }
                if s.drag_stopped() || !ui.input(|i| i.pointer.any_down()) {
                    click |= g.is_click();
                    gesture = None;
                }
            }
            if click {
                let pos = s.interact_pointer_pos();
                edit_at(ui.ctx(), id, &out.galley, out.galley_pos, pos);
            }
            if number.is_some() {
                s.clone()
                    .on_hover_cursor(egui::CursorIcon::ResizeHorizontal);
            }
            response = response.union(s);
        }
        match gesture {
            Some(g) => {
                ui.data_mut(|d| d.insert_temp(state, g));
            }
            None => ui.data_mut(|d| d.remove::<Gesture>(state)),
        }
        if *text != before {
            response.mark_changed();
            ui.ctx().request_repaint();
        }
        response
    }
}

#[cfg(test)]
#[allow(
    clippy::float_cmp,
    reason = "the values are rounded, so equality is exact"
)]
mod tests {
    use amg_core::Dimension;

    use super::*;

    const NONE: Modifiers = Modifiers::NONE;

    #[test]
    fn steps_follow_the_unit_and_the_magnitude() {
        let l = Dimension::LENGTH;
        for (v, want) in [
            (0.0, 1.0),
            (0.5, 0.01),
            (5.0, 0.1),
            (10.0, 1.0),
            (-99.0, 1.0),
            (100.0, 10.0),
            (0.000_5, 0.001),
        ] {
            let got = scrub_step(l, v, false);
            assert!((got - want).abs() < 1e-12, "{v}: {got}");
        }
        assert_eq!(scrub_step(Dimension::ANGLE, 270.0, false), 1.0);
        assert_eq!(scrub_step(Dimension::NONE, 270.0, true), 1.0);
    }

    #[test]
    fn modifiers_scale_the_step_without_jumps_and_limits_do_not_stick() {
        let mut s = Scrub::new(Dimension::LENGTH, 10.0, ScrubLimits::range(0.0, 15.0));
        assert_eq!(s.update(3.9, NONE), 10.0);
        assert_eq!(s.update(8.0, NONE), 12.0);
        // Shift mid-drag: from 12, in tenths.
        assert_eq!(s.update(8.0, Modifiers::SHIFT), 12.0);
        assert_eq!(s.update(16.0, Modifiers::SHIFT), 12.2);
        // Ctrl: tens, clamped.
        assert_eq!(s.update(16.0, Modifiers::CTRL), 12.2);
        assert_eq!(s.update(60.0, Modifiers::CTRL), 15.0);
        // Back from the limit at once.
        assert_eq!(s.update(56.0, Modifiers::CTRL), 5.0);
    }

    #[test]
    fn counts_stay_whole() {
        let limits = ScrubLimits::at_least(1.0).integer();
        let mut s = Scrub::new(Dimension::NONE, 3.0, limits);
        assert_eq!(s.update(8.0, Modifiers::SHIFT), 5.0);
        let mut s = Scrub::new(Dimension::NONE, 3.0, limits);
        assert_eq!(s.update(-400.0, NONE), 1.0);
    }

    #[test]
    fn limits_convert_into_the_display_unit() {
        let l = ScrubLimits::range(0.0, std::f64::consts::PI)
            .in_unit(Dimension::ANGLE, Some(Unit::Degree));
        assert_eq!((l.min, l.max), (0.0, 180.0));
        let l = ScrubLimits::at_least(25.4).in_unit(Dimension::LENGTH, Some(Unit::Inch));
        assert_eq!(l.min, 1.0);
        assert_eq!(l.max, f64::INFINITY);
    }
}
