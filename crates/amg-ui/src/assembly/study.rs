//! The Motion Study tool (S06 §6, §7, ASM-06; Fusion: Motion Study) and the browser folder
//! "Motion Studies" with the saved ones.
//!
//! - **Joints:** a click on a joint's glyph or a choice in the drop-down adds a track for its
//!   first value that has none yet, with one point (step 0, the current value). A track is a
//!   list of points (step, expression): linear between points, constant outside them. Its graph
//!   shows the curve; a click or drag on it goes to that step, a double click adds a point.
//! - **Frames:** every change computes the whole study again as a job
//!   ([`motion::play`]) with a progress bar and a stop button; the last frame stays shown
//!   meanwhile and the UI thread only reads finished frames.
//! - **Player:** step slider, Play / Pause, speed, and *Once*, *Loop* or *Back and Forth*. The
//!   frames show in the placement overlay. A step the mechanism cannot reach says why.
//! - **Use this Frame** leaves the shown frame as one pending move (one `SetPendingPositions`
//!   undo entry; Direct mode: `PlaceOccurrences`) and keeps the dialog open.
//! - **OK** saves the study (`AddExt`, or `SetExt` for an edit) as one undo entry; the parts go
//!   back to where they were. Esc / Cancel drops the changes of the study.

use std::borrow::Cow;
use std::sync::Arc;
use std::time::Instant;

use amg_doc::joints::{AsmError, ValueSel};
use amg_doc::{Command, DocEvent, ExtKey, FeatureId, ParamTable, UnitPrefs};
use amg_features::assembly::motion::{
    self, EvalTrack, MAX_STEPS, MOTION_STUDY_KIND, MotionStudy, Playback, Track,
};
use amg_jobs::{JobError, JobHandle};

use super::joint::{ExprField, dim_of, release_preview, value_label};
use super::motion::{JointList, progress_row, show_placements, stop_text};
use super::state::AssemblyLayer;
use crate::app::{AppCx, CmdEnv, CommitBatch};
use crate::browser::{BrowserNode, NodeKey};
use crate::busy::BusyGate;
use crate::command::{CmdId, Enablement};
use crate::icons::ids;
use crate::input::ViewportEvent;
use crate::module::IconId;
use crate::notify::Notification;
use crate::select::EntityFilter;
use crate::tool::{FinishReason, InputResult, Tool, ToolCx, ToolInit};
use crate::widgets::{DialogAction, DialogFrame, NumberField};

/// The Motion Study command.
pub const MOTION_STUDY_CMD: CmdId = CmdId("assembly.motion_study");
/// Undo label of "Use this Frame".
pub const USE_FRAME_LABEL: &str = "Use Motion Study Frame";
/// Key of the browser folder.
pub const STUDIES_FOLDER: NodeKey = NodeKey::new("assembly.motion_studies");
/// Prefix of a study row's key (`assembly.motion_study/<ext id>`).
const ROW_PREFIX: &str = "assembly.motion_study/";
/// Playback speed of a new dialog, steps per second.
const DEFAULT_SPEED: f64 = 30.0;
/// Width of the value texts right of a track's graph, points.
const GRAPH_TEXT: f32 = 56.0;
/// Height of a track's graph, points.
const GRAPH_HEIGHT: f32 = 48.0;

/// Accessible names of the dialog's widgets (a track's and a point's follow its name).
pub mod labels {
    /// Menu: open a saved study.
    pub const EDIT: &str = "Edit Motion Study";
    /// The study's name.
    pub const NAME: &str = "Name";
    /// The last step.
    pub const STEPS: &str = "Steps";
    /// Adds a joint.
    pub const ADD_JOINT: &str = "Add Joint";
    /// The shown step.
    pub const STEP: &str = "Step";
    /// Starts the player.
    pub const PLAY: &str = "Play";
    /// Pauses the player.
    pub const PAUSE: &str = "Pause";
    /// Steps per second.
    pub const SPEED: &str = "Speed";
    /// Makes the shown frame a pending move.
    pub const USE_FRAME: &str = "Use this Frame";
    /// "Add Point <track>".
    pub const ADD_POINT: &str = "Add Point";
    /// "Remove <track>" and "Remove <track> point <n>".
    pub const REMOVE: &str = "Remove";
}

/// What the player does at the last step.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub enum LoopMode {
    /// Stops there.
    #[default]
    Once,
    /// Starts again at step 0.
    Loop,
    /// Plays backwards to step 0, and so on.
    BackAndForth,
}

impl LoopMode {
    /// Every mode, in dialog order.
    pub const ALL: [LoopMode; 3] = [LoopMode::Once, LoopMode::Loop, LoopMode::BackAndForth];

    /// Its label.
    pub fn label(self) -> &'static str {
        match self {
            LoopMode::Once => "Once",
            LoopMode::Loop => "Loop",
            LoopMode::BackAndForth => "Back and Forth",
        }
    }
}

/// Where the player is after `by` more steps from `pos`, going `forward` or back, in a study
/// whose last step is `last`: position, direction, still playing.
fn advance(pos: f64, forward: bool, by: f64, last: f64, mode: LoopMode) -> (f64, bool, bool) {
    match mode {
        LoopMode::Once => {
            let p = pos + by;
            (p.min(last), true, p < last)
        }
        LoopMode::Loop => {
            // The last step is shown as long as the others: the round is `last + 1` long.
            ((pos + by) % (last + 1.0), true, true)
        }
        LoopMode::BackAndForth => {
            let unfolded = if forward { pos } else { 2.0 * last - pos };
            let p = (unfolded + by) % (2.0 * last);
            if p <= last {
                (p, true, true)
            } else {
                (2.0 * last - p, false, true)
            }
        }
    }
}

#[derive(Debug)]
struct KeyRow {
    step: f64,
    field: ExprField,
}

#[derive(Debug)]
struct TrackRow {
    joint: FeatureId,
    value: ValueSel,
    keys: Vec<KeyRow>,
}

impl TrackRow {
    fn sort(&mut self) {
        self.keys.sort_by(|a, b| a.step.total_cmp(&b.step));
    }
}

/// The running player.
#[derive(Debug)]
struct Player {
    /// Position in steps.
    pos: f64,
    forward: bool,
    last: Option<Instant>,
}

/// The Motion Study tool (see the module docs).
#[derive(Debug)]
pub struct MotionStudyTool {
    /// The edited record and its study as saved.
    edit: Option<(ExtKey, MotionStudy)>,
    joints: JointList,
    name: String,
    steps: u32,
    tracks: Vec<TrackRow>,
    /// The frames must be computed (again).
    dirty: bool,
    job: Option<JobHandle<Playback, AsmError>>,
    gate: BusyGate,
    playback: Option<Playback>,
    /// Why there are no frames for the study as it is.
    error: Option<String>,
    step: u32,
    player: Option<Player>,
    mode: LoopMode,
    speed: f64,
    /// The step whose frame is in the scene (`None`: none, or an older playback's).
    shown: Option<u32>,
    overlay: bool,
    /// "Use this Frame" was submitted and is not evaluated yet.
    used: bool,
    units: UnitPrefs,
}

impl MotionStudyTool {
    fn new(init: &ToolInit<'_>) -> MotionStudyTool {
        MotionStudyTool {
            edit: None,
            joints: JointList::default(),
            name: motion::next_name(init.env.design),
            steps: motion::DEFAULT_STEPS,
            tracks: Vec::new(),
            dirty: false,
            job: None,
            gate: BusyGate::default(),
            playback: None,
            error: None,
            step: 0,
            player: None,
            mode: LoopMode::default(),
            speed: DEFAULT_SPEED,
            shown: None,
            overlay: false,
            used: false,
            units: init.env.design.meta().default_units.clone(),
        }
    }

    fn load(&mut self, key: ExtKey, study: MotionStudy, params: &ParamTable) {
        self.name.clone_from(&study.name);
        self.steps = study.steps;
        self.tracks = study
            .tracks
            .iter()
            .map(|t| TrackRow {
                joint: t.joint,
                value: t.value,
                keys: t
                    .keys
                    .iter()
                    .map(|(step, e)| KeyRow {
                        step: *step,
                        field: ExprField::of(e, dim_of(t.value), params),
                    })
                    .collect(),
            })
            .collect();
        self.edit = Some((key, study));
        self.changed();
    }

    // ---- scripting / tests ----

    /// The joints that can be driven.
    pub fn joints(&self) -> &JointList {
        &self.joints
    }

    /// Sets the name.
    pub fn set_name(&mut self, name: &str) {
        name.clone_into(&mut self.name);
    }

    /// Sets the last step.
    pub fn set_steps(&mut self, steps: u32) {
        self.steps = steps;
        self.changed();
    }

    /// Adds a track for the first value of `joint` without one, starting at its current value;
    /// false if every value has one (or `joint` is not in the list).
    pub fn add_joint(&mut self, env: &CmdEnv<'_>, joint: FeatureId) -> bool {
        let Some(values) = self.joints.get(joint).map(|e| e.kind.values()) else {
            return false;
        };
        let free = values.iter().copied().find(|v| {
            !self
                .tracks
                .iter()
                .any(|t| t.joint == joint && t.value == *v)
        });
        let Some(value) = free else {
            return false;
        };
        let now = motion::joint_value(env.design, env.evaluated, joint, value).unwrap_or(0.0);
        self.tracks.push(TrackRow {
            joint,
            value,
            keys: vec![KeyRow {
                step: 0.0,
                field: self.field(value, now),
            }],
        });
        self.changed();
        true
    }

    /// Sets the point of track `track` at `step` to the expression `text`, adding it if there
    /// is none.
    pub fn set_point(&mut self, track: usize, step: f64, text: &str) {
        let Some(t) = self.tracks.get_mut(track) else {
            return;
        };
        #[allow(clippy::float_cmp, reason = "the same stored step")]
        match t.keys.iter_mut().find(|k| k.step == step) {
            Some(k) => text.clone_into(&mut k.field.text),
            None => {
                t.keys.push(KeyRow {
                    step,
                    field: ExprField::new(text, dim_of(t.value)),
                });
                t.sort();
            }
        }
        self.changed();
    }

    /// Shows `step` (pauses the player).
    pub fn set_step(&mut self, step: u32) {
        self.player = None;
        self.step = step.min(self.steps);
    }

    /// The shown step.
    pub fn step(&self) -> u32 {
        self.step
    }

    /// Sets what the player does at the last step.
    pub fn set_loop_mode(&mut self, mode: LoopMode) {
        self.mode = mode;
    }

    /// Plays from the shown step (from step 0 at the end), computing the frames first if they
    /// were stopped.
    pub fn play(&mut self) {
        if self.playback.is_none() && self.job.is_none() {
            self.dirty = true;
        }
        let from = if self.step >= self.steps {
            0
        } else {
            self.step
        };
        self.player = Some(Player {
            pos: f64::from(from),
            forward: true,
            last: None,
        });
    }

    /// Pauses the player.
    pub fn pause(&mut self) {
        self.player = None;
    }

    /// The player runs.
    pub fn playing(&self) -> bool {
        self.player.is_some()
    }

    /// The frames are being computed.
    pub fn busy(&self) -> bool {
        self.job.is_some() || self.dirty
    }

    /// The computed frames of the study as it is.
    pub fn playback(&self) -> Option<&Playback> {
        self.playback.as_ref().filter(|_| !self.busy())
    }

    /// The study as the dialog has it, points in step order.
    pub fn study(&self) -> MotionStudy {
        MotionStudy {
            name: self.name.trim().to_owned(),
            steps: self.steps,
            tracks: self
                .tracks
                .iter()
                .map(|t| {
                    let mut keys: Vec<_> =
                        t.keys.iter().map(|k| (k.step, k.field.stored())).collect();
                    keys.sort_by(|a, b| a.0.total_cmp(&b.0));
                    Track {
                        joint: t.joint,
                        value: t.value,
                        keys,
                    }
                })
                .collect(),
        }
    }

    // ---- state ----

    fn field(&self, value: ValueSel, v: f64) -> ExprField {
        let dim = dim_of(value);
        ExprField::new(&crate::manip::field_text(v, dim, &self.units), dim)
    }

    /// The study changed: its frames are out of date.
    fn changed(&mut self) {
        self.dirty = true;
        self.step = self.step.min(self.steps);
    }

    fn abort(&mut self) {
        if let Some(j) = self.job.take() {
            j.cancel();
        }
    }

    /// The tracks with the texts as typed (a bound parameter's new text is not in the design
    /// yet), or the first problem.
    fn typed(&self, params: &ParamTable) -> Result<Vec<EvalTrack>, String> {
        self.study().validate().map_err(|e| sentence(&e))?;
        self.tracks
            .iter()
            .map(|t| {
                let mut keys = t
                    .keys
                    .iter()
                    .map(|k| Ok((k.step, k.field.value(params, &self.units)?)))
                    .collect::<Result<Vec<_>, String>>()
                    .map_err(|e| format!("{}: {e}", self.track_name(t)))?;
                keys.sort_by(|a, b| a.0.total_cmp(&b.0));
                Ok(EvalTrack {
                    joint: t.joint,
                    value: t.value,
                    keys,
                })
            })
            .collect()
    }

    /// Starts the job for a changed study.
    fn compute(&mut self, cx: &mut ToolCx<'_>) {
        self.dirty = false;
        self.abort();
        self.error = None;
        if self.tracks.is_empty() {
            self.playback = None;
            return;
        }
        let mut study = self.study();
        let env = cx.env();
        match self.typed(env.design.params()) {
            Ok(_) => {}
            Err(e) => {
                self.playback = None;
                self.error = Some(e);
                return;
            }
        }
        for (t, row) in study.tracks.iter_mut().zip(&self.tracks) {
            let mut rows: Vec<&KeyRow> = row.keys.iter().collect();
            rows.sort_by(|a, b| a.step.total_cmp(&b.step));
            for (k, r) in t.keys.iter_mut().zip(rows) {
                k.1 = r.field.preview();
            }
        }
        let evaluated = Arc::clone(env.evaluated);
        let app = cx.app();
        let design = app.doc_tab().document.snapshot();
        self.job = Some(motion::play(app.jobs(), design, evaluated, study, None));
    }

    fn poll(&mut self) {
        let Some(r) = self.job.as_mut().and_then(JobHandle::try_take) else {
            return;
        };
        self.job = None;
        self.shown = None;
        match r {
            Ok(p) => self.playback = Some(p),
            // Cancelled from the job panel.
            Err(JobError::Cancelled) => self.interrupted(),
            Err(e) => {
                self.playback = None;
                self.player = None;
                self.error = Some(match e {
                    JobError::Failed(AsmError::Study(m)) => sentence(&m),
                    e => e.to_string(),
                });
            }
        }
    }

    /// The computation was stopped: there are no frames until a change or Play.
    fn interrupted(&mut self) {
        self.playback = None;
        self.player = None;
        self.error = Some("Stopped. Play computes the motion again.".to_owned());
    }

    /// Moves the player on.
    fn tick(&mut self, cx: &mut ToolCx<'_>) {
        let Some(p) = &mut self.player else {
            return;
        };
        cx.app().request_repaint();
        if self.job.is_some() || self.playback.is_none() {
            // Wait at the first step until the frames are there.
            p.last = None;
            return;
        }
        let now = Instant::now();
        let dt = p.last.map_or(0.0, |l| now.duration_since(l).as_secs_f64());
        p.last = Some(now);
        let (pos, forward, on) = advance(
            p.pos,
            p.forward,
            dt * self.speed,
            f64::from(self.steps),
            self.mode,
        );
        (p.pos, p.forward) = (pos, forward);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "0 ..= steps"
        )]
        {
            self.step = (pos.floor() as u32).min(self.steps);
        }
        if !on {
            self.player = None;
        }
    }

    /// Shows the frame of the step in the scene.
    fn show(&mut self, cx: &mut ToolCx<'_>) {
        let Some(pb) = &self.playback else {
            if self.overlay && !self.busy() {
                self.overlay = false;
                self.shown = None;
                show_placements(cx, None);
                cx.app().request_repaint();
            }
            return;
        };
        if self.shown == Some(self.step) {
            return;
        }
        if let Some(f) = pb.frames.get(self.step as usize) {
            let f = Arc::clone(f);
            self.shown = Some(self.step);
            self.overlay = true;
            show_placements(cx, Some(f));
            cx.app().request_repaint();
        }
    }

    // ---- commits ----

    /// Why OK is disabled, if it is.
    pub fn problem(&self, env: &CmdEnv<'_>) -> Option<String> {
        if self.name.trim().is_empty() {
            return Some("The study needs a name".to_owned());
        }
        if self.tracks.is_empty() {
            return Some("Add a joint".to_owned());
        }
        self.typed(env.design.params()).err()
    }

    /// The commit that saves the study; `None` if OK is not possible or nothing changed.
    pub fn commit_batch(&self, env: &CmdEnv<'_>) -> Option<CommitBatch> {
        if self.problem(env).is_some() {
            return None;
        }
        let study = self.study();
        let Some((key, old)) = &self.edit else {
            return Some(CommitBatch {
                label: "Motion Study".into(),
                commands: vec![study.add_command()],
            });
        };
        let mut commands: Vec<Command> = Vec::new();
        if study != *old {
            commands.push(study.command(key.clone()));
        }
        let params = env.design.params();
        commands.extend(
            self.tracks
                .iter()
                .flat_map(|t| &t.keys)
                .filter_map(|k| k.field.changed(params))
                .map(|(id, expr)| Command::SetParamExpr { id, expr }),
        );
        (!commands.is_empty()).then(|| CommitBatch {
            label: labels::EDIT.into(),
            commands,
        })
    }

    /// Why "Use this Frame" is disabled, if it is.
    pub fn use_frame_problem(&self) -> Option<&'static str> {
        if self.used || self.busy() {
            return Some("The motion is being computed");
        }
        match &self.playback {
            None => Some("There is no frame"),
            Some(p) if p.command(self.step as usize).is_none() => {
                Some("The components are already there")
            }
            Some(_) => None,
        }
    }

    /// Submits the shown frame as one pending move; the dialog stays open.
    fn use_frame(&mut self, cx: &mut ToolCx<'_>) {
        self.player = None;
        if self.use_frame_problem().is_some() {
            return;
        }
        let command = self
            .playback
            .as_ref()
            .and_then(|p| p.command(self.step as usize));
        if let Some(c) = command {
            self.used = true;
            cx.app().submit(CommitBatch {
                label: USE_FRAME_LABEL.into(),
                commands: vec![c],
            });
        }
    }

    // ---- dialog ----

    /// "Joint1 Rotation".
    fn track_name(&self, t: &TrackRow) -> String {
        format!("{} {}", self.joints.label(t.joint), value_label(t.value))
    }

    fn tracks_ui(&mut self, ui: &mut egui::Ui, env: &CmdEnv<'_>) {
        let params = env.design.params();
        let evaluated = self.typed(params).ok();
        let names: Vec<String> = self.tracks.iter().map(|t| self.track_name(t)).collect();
        let mut remove = None;
        let mut goto = None;
        let mut changed = false;
        for (i, name) in names.iter().enumerate() {
            let curve = evaluated.as_ref().map(|e| &e[i]);
            let dim = dim_of(self.tracks[i].value);
            let mut add_at = None;
            ui.horizontal(|ui| {
                ui.strong(name);
                if named_button(ui, ids::PLUS, "+", format!("{} {name}", labels::ADD_POINT)) {
                    add_at = Some(self.step);
                }
                if named_button(ui, ids::CLOSE, "x", format!("{} {name}", labels::REMOVE)) {
                    remove = Some(i);
                }
            });
            if let Some(c) = curve {
                let g = graph(ui, name, c, self.steps, self.step, &|v| {
                    crate::manip::field_text(v, dim, &self.units)
                });
                match g {
                    Some(GraphAction::Goto(s)) => goto = Some(s),
                    Some(GraphAction::Add(s)) => add_at = Some(s),
                    None => {}
                }
            }
            if let (Some(s), Some(c)) = (add_at, curve) {
                let step = f64::from(s);
                #[allow(clippy::float_cmp, reason = "the same stored step")]
                let exists = self.tracks[i].keys.iter().any(|k| k.step == step);
                if !exists {
                    let field = self.field(self.tracks[i].value, c.at(step));
                    let t = &mut self.tracks[i];
                    t.keys.push(KeyRow { step, field });
                    t.sort();
                    changed = true;
                }
            }
            changed |= keys_ui(
                ui,
                &mut self.tracks[i],
                i,
                name,
                self.steps,
                params,
                &self.units,
            );
            ui.separator();
        }
        if let Some(i) = remove {
            self.tracks.remove(i);
            changed = true;
        }
        if let Some(s) = goto {
            self.set_step(s);
        }
        if changed {
            self.changed();
        }
    }

    fn player_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            let text = if self.playing() {
                labels::PAUSE
            } else {
                labels::PLAY
            };
            let can = self.playing() || !self.tracks.is_empty();
            if ui.add_enabled(can, egui::Button::new(text)).clicked() {
                if self.playing() {
                    self.pause();
                } else {
                    self.play();
                }
            }
            let mut s = self.step;
            let r = ui.add(
                egui::Slider::new(&mut s, 0..=self.steps)
                    .integer()
                    .show_value(false),
            );
            r.widget_info(|| egui::WidgetInfo::slider(true, f64::from(s), labels::STEP));
            if r.changed() {
                self.set_step(s);
            }
            ui.label(format!("Step {} / {}", self.step, self.steps));
        });
        ui.horizontal(|ui| {
            for m in LoopMode::ALL {
                if ui.selectable_label(self.mode == m, m.label()).clicked() {
                    self.mode = m;
                }
            }
            let l = ui.label(labels::SPEED);
            NumberField::new(&mut self.speed)
                .range(1.0..=1000.0)
                .suffix(" steps/s")
                .max_decimals(0)
                .show(ui)
                .labelled_by(l.id);
        });
    }

    /// Why the shown step, or another one, stops short.
    fn stop_note(&self, env: &CmdEnv<'_>) -> Option<String> {
        let p = self.playback.as_ref()?;
        if let Some(s) = p.stop(self.step) {
            let i = self.step as usize;
            return Some(stop_text(s, env, &self.joints, &|f| {
                p.joint_state(i, f).cloned()
            }));
        }
        let (first, _) = p.stops.first()?;
        Some(match p.stops.len() {
            1 => format!("Step {first} stops short of its values"),
            n => format!("{n} steps stop short of their values, the first is step {first}"),
        })
    }
}

/// `s` with a capital first letter.
fn sentence(s: &str) -> String {
    let mut c = s.chars();
    c.next()
        .map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

/// An icon button (`fallback` without the icon), with `name` as its accessible name and
/// tooltip.
fn named_button(ui: &mut egui::Ui, icon: IconId, fallback: &str, name: String) -> bool {
    let r = match crate::icons::image(ui, icon, crate::icons::SIZE_PT, true) {
        Some(i) => ui.add(egui::Button::image(i)),
        None => ui.button(fallback.to_owned()),
    };
    r.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, true, &name));
    r.on_hover_text(name).clicked()
}

/// The points of a track; true if one changed.
fn keys_ui(
    ui: &mut egui::Ui,
    t: &mut TrackRow,
    track: usize,
    name: &str,
    steps: u32,
    params: &ParamTable,
    units: &UnitPrefs,
) -> bool {
    let mut changed = false;
    let mut sort = false;
    let mut remove = None;
    let only = t.keys.len() == 1;
    ui.push_id(("amg_motion_study_keys", track), |ui| {
        for (n, k) in t.keys.iter_mut().enumerate() {
            let point = format!("{name} point {}", n + 1);
            ui.horizontal(|ui| {
                let l = ui.label(labels::STEP);
                ui.spacing_mut().interact_size.x = 52.0;
                // A point beyond the steps is an error to fix, not moved behind the user's back
                // (the number of steps may be half typed).
                let last = f64::from(steps).max(k.step);
                let r = NumberField::new(&mut k.step)
                    .range(0.0..=last)
                    .max_decimals(0)
                    .show(ui)
                    .labelled_by(l.id);
                changed |= r.changed();
                // Rows keep their places while one is being edited.
                sort |= r.drag_stopped() || r.lost_focus();
                ui.add_enabled_ui(!only, |ui| {
                    let name = format!("{} {point}", labels::REMOVE);
                    if named_button(ui, ids::CLOSE, "x", name) {
                        remove = Some(n);
                    }
                });
                changed |= k.field.ui(ui, &point, params, units);
            });
        }
    });
    if let Some(n) = remove {
        t.keys.remove(n);
        changed = true;
    }
    if sort {
        t.sort();
    }
    changed
}

/// What the user did with a graph.
enum GraphAction {
    Goto(u32),
    Add(u32),
}

/// One track's value over the steps: the curve, its points, the shown step, and the lowest and
/// highest value as text.
fn graph(
    ui: &mut egui::Ui,
    name: &str,
    t: &EvalTrack,
    steps: u32,
    step: u32,
    text: &dyn Fn(f64) -> String,
) -> Option<GraphAction> {
    let size = egui::vec2(ui.available_width().clamp(200.0, 340.0), GRAPH_HEIGHT);
    let (rect, r) = ui.allocate_exact_size(size, egui::Sense::click_and_drag());
    r.widget_info(|| {
        egui::WidgetInfo::labeled(egui::WidgetType::Other, true, format!("{name} graph"))
    });
    let last = f64::from(steps);
    let (lo, hi) = t
        .keys
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), (_, v)| {
            (lo.min(*v), hi.max(*v))
        });
    // The curve on the left, the range of its values on the right.
    let plot = rect.with_max_x(rect.right() - GRAPH_TEXT);
    let inner = plot.shrink(6.0);
    let span = if hi > lo { hi - lo } else { 1.0 };
    #[allow(clippy::cast_possible_truncation, reason = "screen points")]
    let at = |s: f64, v: f64| {
        let up = if hi > lo { (v - lo) / span } else { 0.5 };
        egui::pos2(
            inner.left() + inner.width() * (s / last) as f32,
            inner.bottom() - inner.height() * up as f32,
        )
    };
    let v = ui.visuals();
    let p = ui.painter_at(rect);
    p.rect_filled(plot, 3.0, v.extreme_bg_color);
    let x = at(f64::from(step), lo).x;
    p.vline(
        x,
        plot.y_range(),
        egui::Stroke::new(1.0, v.weak_text_color()),
    );
    let color = v.selection.bg_fill;
    let mut line: Vec<egui::Pos2> = vec![at(0.0, t.at(0.0))];
    line.extend(t.keys.iter().map(|(s, v)| at(*s, *v)));
    line.push(at(last, t.at(last)));
    p.add(egui::Shape::line(line, egui::Stroke::new(2.0, color)));
    for (s, v) in &t.keys {
        p.circle_filled(at(*s, *v), 3.5, color);
    }
    let font = egui::TextStyle::Small.resolve(ui.style());
    let corner = |pos, align, s: String| {
        p.text(pos, align, s, font.clone(), v.weak_text_color());
    };
    if hi > lo {
        corner(rect.right_top(), egui::Align2::RIGHT_TOP, text(hi));
        corner(rect.right_bottom(), egui::Align2::RIGHT_BOTTOM, text(lo));
    } else {
        corner(rect.right_top(), egui::Align2::RIGHT_TOP, text(lo));
    }
    let pos = r.interact_pointer_pos()?;
    let s = f64::from((pos.x - inner.left()) / inner.width()).clamp(0.0, 1.0) * last;
    #[allow(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "0 ..= steps"
    )]
    let s = s.round() as u32;
    if r.double_clicked() {
        Some(GraphAction::Add(s))
    } else if r.clicked() || r.dragged() {
        Some(GraphAction::Goto(s))
    } else {
        None
    }
}

impl Tool for MotionStudyTool {
    fn id(&self) -> CmdId {
        MOTION_STUDY_CMD
    }

    fn label(&self) -> Cow<'static, str> {
        if self.edit.is_some() {
            labels::EDIT.into()
        } else {
            "Motion Study".into()
        }
    }

    fn start(&mut self, cx: &mut ToolCx<'_>) {
        self.joints.refresh(cx);
        let key = cx
            .app()
            .doc_layer::<AssemblyLayer>()
            .and_then(AssemblyLayer::take_study);
        if let Some(k) = key {
            let env = cx.env();
            let study = env
                .design
                .ext(&k)
                .and_then(|r| MotionStudy::from_record(r).ok());
            if let Some(s) = study {
                self.load(k, s, env.design.params());
            }
        }
    }

    fn input(&mut self, ev: &ViewportEvent, cx: &mut ToolCx<'_>) -> InputResult {
        if let Some(j) = self.joints.input(ev, cx) {
            self.add_joint(&cx.env(), j);
            cx.app().request_repaint();
            return InputResult::Consumed;
        }
        InputResult::Ignored
    }

    fn update(&mut self, cx: &mut ToolCx<'_>) {
        // Evaluated anew (a used frame, undo, a parameter): the frames start from there.
        if self.joints.refresh(cx) {
            self.used = false;
            self.dirty = true;
        }
        if self.dirty {
            self.compute(cx);
        }
        self.poll();
        self.tick(cx);
        self.show(cx);
    }

    fn overlay(&mut self, out: &mut amg_render::OverlayList, cx: &ToolCx<'_>) {
        let picked: Vec<FeatureId> = self.tracks.iter().map(|t| t.joint).collect();
        let frame = self
            .playback
            .as_ref()
            .and_then(|p| p.frames.get(self.step as usize));
        let stop = self.playback.as_ref().and_then(|p| p.stop(self.step));
        self.joints.draw(out, cx, frame, &picked, stop);
    }

    fn dialog_ui(&mut self, ui: &mut egui::Ui, cx: &mut ToolCx<'_>) -> bool {
        let env = cx.env();
        let problem = self.problem(&env);
        let ok = match &problem {
            Some(p) => Enablement::disabled(p.clone()),
            None => Enablement::Enabled,
        };
        let progress = self.job.as_ref().map(|j| j.progress().fraction);
        let busy = self.gate.show(ui.ctx(), progress.is_some());
        let title = self.label();
        let before = (self.step, self.dirty, self.playing());
        let mut stop = false;
        let mut use_frame = false;
        let action = DialogFrame::new(&title)
            .ok_enabled(ok)
            .show_inside(ui, |ui| {
                ui.horizontal(|ui| {
                    let l = ui.label(labels::NAME);
                    ui.add(egui::TextEdit::singleline(&mut self.name).desired_width(170.0))
                        .labelled_by(l.id);
                    let l = ui.label(labels::STEPS);
                    let r = NumberField::new(&mut self.steps)
                        .range(1..=MAX_STEPS)
                        .show(ui)
                        .labelled_by(l.id);
                    if r.changed() {
                        self.changed();
                    }
                });
                ui.horizontal(|ui| {
                    ui.label(labels::ADD_JOINT);
                    let picked =
                        self.joints
                            .combo(ui, labels::ADD_JOINT, None, "Select or click a joint");
                    if let Some(j) = picked {
                        self.add_joint(&env, j);
                    }
                });
                ui.separator();
                egui::ScrollArea::vertical()
                    .max_height(240.0)
                    .auto_shrink([true, true])
                    .show(ui, |ui| self.tracks_ui(ui, &env));
                self.player_ui(ui);
                if busy && let Some(f) = progress {
                    stop = progress_row(ui, f, "Computing");
                }
                // A problem of the study is already next to OK.
                if problem.is_none()
                    && let Some(e) = &self.error
                {
                    ui.colored_label(ui.visuals().error_fg_color, e);
                }
                if let Some(t) = self.stop_note(&env) {
                    ui.colored_label(ui.visuals().warn_fg_color, t);
                }
                let why = self.use_frame_problem();
                let mut b = ui.add_enabled(why.is_none(), egui::Button::new(labels::USE_FRAME));
                b = match why {
                    Some(w) => b.on_disabled_hover_text(w),
                    None => b.on_hover_text("Leaves the components here as a pending move"),
                };
                use_frame = b.clicked();
            });
        if stop {
            self.abort();
            self.interrupted();
        }
        if use_frame {
            self.use_frame(cx);
        }
        if stop || use_frame || before != (self.step, self.dirty, self.playing()) {
            cx.app().request_repaint();
        }
        match action {
            DialogAction::Ok => cx.request_finish(FinishReason::Commit),
            DialogAction::Cancel => cx.request_finish(FinishReason::Cancel),
            DialogAction::None => {}
        }
        true
    }

    fn pick_filter(&self) -> EntityFilter {
        EntityFilter::NONE
    }

    fn status_hint(&self) -> Option<Cow<'static, str>> {
        Some(if self.tracks.is_empty() {
            "Motion Study: click a joint to move".into()
        } else {
            "Motion Study: set values at steps and play; OK saves the study".into()
        })
    }

    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn finish(&mut self, reason: FinishReason, cx: &mut ToolCx<'_>) -> Option<CommitBatch> {
        self.abort();
        self.player = None;
        if self.overlay {
            self.overlay = false;
            if self.used {
                // The used frame stays shown until the evaluation caught up.
                release_preview(cx, true);
            } else {
                show_placements(cx, None);
            }
        }
        if reason == FinishReason::Commit {
            self.commit_batch(&cx.env())
        } else {
            None
        }
    }
}

/// The Motion Study tool factory.
pub(super) fn start_motion_study(init: &ToolInit<'_>) -> Box<dyn Tool> {
    Box::new(MotionStudyTool::new(init))
}

// ---- browser ------------------------------------------------------------------------------------

/// The row key of a saved study.
pub fn row_key(key: &ExtKey) -> NodeKey {
    NodeKey::owned(format!("{ROW_PREFIX}{}", key.id))
}

/// The record key of a study row.
pub fn key_of_row(node: &NodeKey) -> Option<ExtKey> {
    let id = node.as_str().strip_prefix(ROW_PREFIX)?.parse().ok()?;
    Some(ExtKey {
        kind: MOTION_STUDY_KIND.to_owned(),
        id,
    })
}

/// The event changes the folder.
pub(super) fn affects_rows(ev: &DocEvent) -> bool {
    matches!(ev, DocEvent::ExtChanged(k) if k.kind == MOTION_STUDY_KIND)
}

/// The "Motion Studies" folder, if there is a study.
pub(super) fn folder(env: &CmdEnv<'_>) -> Option<BrowserNode> {
    let rows: Vec<BrowserNode> = motion::studies(env.design)
        .into_iter()
        .map(|(k, r)| match r {
            Ok(s) => BrowserNode::new(row_key(&k), s.name)
                .icon(crate::icons::cmd::ASSEMBLY_MOTION_STUDY)
                .renamable(),
            Err(_) => BrowserNode::new(row_key(&k), format!("Motion Study {} (unreadable)", k.id))
                .badge(Some(amg_core::Severity::Error)),
        })
        .collect();
    (!rows.is_empty()).then(|| {
        BrowserNode::new(STUDIES_FOLDER, "Motion Studies")
            .icon(ids::FOLDER)
            .children(rows)
    })
}

/// Opens the Motion Study tool on the record under `key`.
pub fn edit(cx: &mut AppCx<'_>, key: ExtKey) {
    if let Enablement::Disabled(why) = super::motion::can_move_joints(&cx.env()) {
        cx.notify(Notification::info("Motion Study", why));
        return;
    }
    if let Some(l) = cx.doc_layer::<AssemblyLayer>() {
        l.request_study(key);
        cx.start_tool(MOTION_STUDY_CMD);
    }
}

/// Deletes the record under `key` (one undo step).
pub fn delete(cx: &mut AppCx<'_>, key: ExtKey) {
    cx.submit(CommitBatch {
        label: "Delete Motion Study".to_owned(),
        commands: vec![motion::delete_command(key)],
    });
}

/// Renames the record under `key` (one undo step).
pub fn rename(cx: &mut AppCx<'_>, key: ExtKey, name: &str) {
    let study = cx
        .env()
        .design
        .ext(&key)
        .and_then(|r| MotionStudy::from_record(r).ok());
    let Some(mut s) = study else {
        return;
    };
    let name = name.trim();
    if name.is_empty() || s.name == name {
        return;
    }
    name.clone_into(&mut s.name);
    cx.submit(CommitBatch {
        label: "Rename Motion Study".to_owned(),
        commands: vec![s.command(key)],
    });
}

#[cfg(test)]
mod tests {
    #![allow(clippy::float_cmp, reason = "exact by construction")]

    use super::*;

    #[test]
    fn the_player_stops_loops_or_turns_back_at_the_last_step() {
        let a = |pos, fwd, by, mode| advance(pos, fwd, by, 10.0, mode);
        assert_eq!(a(8.0, true, 1.0, LoopMode::Once), (9.0, true, true));
        assert_eq!(a(8.0, true, 5.0, LoopMode::Once), (10.0, true, false));
        assert_eq!(a(8.0, true, 2.0, LoopMode::Loop), (10.0, true, true));
        assert_eq!(a(8.0, true, 5.0, LoopMode::Loop), (2.0, true, true));
        assert_eq!(
            a(8.0, true, 5.0, LoopMode::BackAndForth),
            (7.0, false, true)
        );
        assert_eq!(
            a(3.0, false, 2.0, LoopMode::BackAndForth),
            (1.0, false, true)
        );
        assert_eq!(
            a(3.0, false, 5.0, LoopMode::BackAndForth),
            (2.0, true, true)
        );
    }

    #[test]
    fn row_keys_round_trip() {
        let k = ExtKey {
            kind: MOTION_STUDY_KIND.to_owned(),
            id: 7,
        };
        assert_eq!(key_of_row(&row_key(&k)), Some(k));
        assert_eq!(key_of_row(&STUDIES_FOLDER), None);
    }
}
