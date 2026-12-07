//! ASM-06: motion studies and the jobs that play them (note §8.2).
//!
//! A [`MotionStudy`] is **not a timeline feature** (as in Fusion): it is an [`ExtRecord`] of
//! kind [`MOTION_STUDY_KIND`], version [`MOTION_STUDY_VERSION`], so it gets undo, save/load and
//! `ExtChanged` events from S01. The record's only mutation path is whole-record replace
//! ([`MotionStudy::add_command`], [`MotionStudy::command`], [`delete_command`]), as for section
//! analyses.
//!
//! Each [`Track`] gives one joint value over the steps `0..=steps`: keys with a step and an
//! expression, linear between keys, constant before the first and after the last.
//!
//! [`play`] computes every step as a job: the tracks' values are driven together
//! ([`AsmDrag::drive_to`]), warm-started from the previous step, so the mechanism stays on its
//! branch. The [`Playback`] lives in memory only. A step the mechanism cannot reach (a limit, a
//! dead centre, a contact) shows how far it got and is listed in [`Playback::stops`];
//! [`Playback::command`] turns a frame into the pending move of "use this frame".
//!
//! Joints of different connected mechanisms (also in different components) are driven by
//! independent sessions. Joints between a moved sub-assembly's inner parts and its outside are
//! not re-solved in a frame, only by the recompute after a commit (as in a drag).

use std::sync::Arc;

use amg_doc::joints::{
    AsmDrag, AsmError, AsmItem, ContactCheck, DragFrame, Drive, JointState, Stop, ValueSel,
    move_command,
};
use amg_doc::{
    Command, Design, DesignMode, DesignSnapshot, Evaluated, Expr, ExtKey, ExtRecord, FeatureId,
    OccurrenceId, Placements,
};
use amg_jobs::{JobCtx, JobHandle, JobSystem, SpawnOptions};
use serde::{Deserialize, Serialize};

use super::link::dim_of;

/// Extension kind of a motion study.
pub const MOTION_STUDY_KIND: &str = "assembly.motion_study";
/// Current record version.
pub const MOTION_STUDY_VERSION: u32 = 1;
/// Steps of a new study (Fusion).
pub const DEFAULT_STEPS: u32 = 100;
/// Most steps of a study (its frames are kept in memory).
pub const MAX_STEPS: u32 = 10_000;

/// Placements closer than this (mm, and matrix entries) are the same place.
const SAME_PLACE: f64 = 1e-9;

/// Keyed values of joints over steps (the record's data).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotionStudy {
    /// Display name (browser row).
    pub name: String,
    /// The last step; the study has `steps + 1` frames.
    pub steps: u32,
    /// The driven joint values.
    pub tracks: Vec<Track>,
}

/// One driven joint value.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Track {
    /// The joint feature.
    pub joint: FeatureId,
    /// The driven value.
    pub value: ValueSel,
    /// `(step, value)`, ascending steps in `0..=steps` (angles or lengths).
    pub keys: Vec<(f64, Expr)>,
}

/// A track with its expressions evaluated (rad or mm).
#[derive(Clone, Debug, PartialEq)]
pub struct EvalTrack {
    /// The joint feature.
    pub joint: FeatureId,
    /// The driven value.
    pub value: ValueSel,
    /// `(step, value)`.
    pub keys: Vec<(f64, f64)>,
}

impl EvalTrack {
    /// The value at `step`: linear between keys, constant outside them.
    pub fn at(&self, step: f64) -> f64 {
        let i = self.keys.partition_point(|(s, _)| *s <= step);
        match (i.checked_sub(1).map(|p| self.keys[p]), self.keys.get(i)) {
            (Some((s0, v0)), Some(&(s1, v1))) if step > s0 => {
                v0 + (v1 - v0) * ((step - s0) / (s1 - s0))
            }
            (Some((_, v)), _) | (None, Some(&(_, v))) => v,
            (None, None) => 0.0,
        }
    }
}

fn decode_err(msg: impl std::fmt::Display) -> serde_json::Error {
    <serde_json::Error as serde::de::Error>::custom(msg)
}

impl MotionStudy {
    /// An empty study of [`DEFAULT_STEPS`] steps.
    pub fn new(name: impl Into<String>) -> MotionStudy {
        MotionStudy {
            name: name.into(),
            steps: DEFAULT_STEPS,
            tracks: Vec::new(),
        }
    }

    /// Checks the steps, that every track has ascending keys inside them and that no joint
    /// value has two tracks.
    ///
    /// # Errors
    /// What is wrong, in words.
    pub fn validate(&self) -> Result<(), String> {
        if !(1..=MAX_STEPS).contains(&self.steps) {
            return Err(format!("a motion study has 1 to {MAX_STEPS} steps"));
        }
        for (i, t) in self.tracks.iter().enumerate() {
            if self.tracks[..i]
                .iter()
                .any(|o| o.joint == t.joint && o.value == t.value)
            {
                return Err("a joint value is driven twice".to_owned());
            }
            if t.keys.is_empty() {
                return Err("a driven joint has no point".to_owned());
            }
            if !t
                .keys
                .iter()
                .all(|(s, _)| (0.0..=f64::from(self.steps)).contains(s))
            {
                return Err(format!("a point is outside the steps 0 to {}", self.steps));
            }
            if !t.keys.windows(2).all(|w| w[0].0 < w[1].0) {
                return Err("two points of a joint are at the same step".to_owned());
            }
        }
        Ok(())
    }

    /// Evaluates the keys with the parameters of `design`.
    ///
    /// # Errors
    /// The first problem of [`MotionStudy::validate`] or of an expression, in words.
    pub fn evaluate(&self, design: &Design) -> Result<Vec<EvalTrack>, String> {
        self.validate()?;
        let units = &design.meta().default_units;
        self.tracks
            .iter()
            .map(|t| {
                let keys = t
                    .keys
                    .iter()
                    .map(|(s, e)| {
                        let q = design
                            .params()
                            .resolve(e, dim_of(t.value), units)
                            .map_err(|e| e.to_string())?;
                        Ok((*s, q.value))
                    })
                    .collect::<Result<_, String>>()?;
                Ok(EvalTrack {
                    joint: t.joint,
                    value: t.value,
                    keys,
                })
            })
            .collect()
    }

    /// The record (kind [`MOTION_STUDY_KIND`], version [`MOTION_STUDY_VERSION`], no blobs).
    pub fn to_record(&self) -> ExtRecord {
        ExtRecord {
            kind: MOTION_STUDY_KIND.to_owned(),
            version: MOTION_STUDY_VERSION,
            data: serde_json::to_value(self).unwrap_or(serde_json::Value::Null),
            blobs: Vec::new(),
        }
    }

    /// Reads a record: kind, version, decode and [`MotionStudy::validate`].
    ///
    /// # Errors
    /// A `serde_json` error describing the first problem.
    pub fn from_record(r: &ExtRecord) -> Result<MotionStudy, serde_json::Error> {
        if r.kind != MOTION_STUDY_KIND {
            return Err(decode_err(format!(
                "record kind `{}` is not `{MOTION_STUDY_KIND}`",
                r.kind
            )));
        }
        if r.version != MOTION_STUDY_VERSION {
            return Err(decode_err(format!(
                "motion study version {} is not supported (this build reads {MOTION_STUDY_VERSION})",
                r.version
            )));
        }
        let s: MotionStudy = serde_json::from_value(r.data.clone())?;
        s.validate().map_err(decode_err)?;
        Ok(s)
    }

    /// Creates this study as a new record (`Command::AddExt`).
    pub fn add_command(&self) -> Command {
        Command::AddExt {
            record: self.to_record(),
        }
    }

    /// Replaces the record under `key` (edit, rename).
    pub fn command(&self, key: ExtKey) -> Command {
        Command::SetExt {
            key,
            record: Some(self.to_record()),
        }
    }
}

/// Deletes the study under `key`.
pub fn delete_command(key: ExtKey) -> Command {
    Command::SetExt { key, record: None }
}

/// Every motion study of `d` in key order, each decoded or with its error.
pub fn studies(d: &Design) -> Vec<(ExtKey, Result<MotionStudy, serde_json::Error>)> {
    d.exts_of_kind(MOTION_STUDY_KIND)
        .map(|(k, r)| (k.clone(), MotionStudy::from_record(r)))
        .collect()
}

/// The first free "Motion Study N" name of `d` (N from 1).
pub fn next_name(d: &Design) -> String {
    let names: Vec<String> = studies(d)
        .into_iter()
        .filter_map(|(_, r)| r.ok().map(|s| s.name))
        .collect();
    (1..)
        .map(|n| format!("Motion Study {n}"))
        .find(|n| !names.contains(n))
        .unwrap_or_else(|| "Motion Study".to_owned())
}

/// The displayed (solved, unwrapped) value of a joint; `None` if `joint` is not an evaluated
/// joint before the marker or has no such value.
pub fn joint_value(
    design: &Design,
    eval: &Evaluated,
    joint: FeatureId,
    sel: ValueSel,
) -> Option<f64> {
    let Some(AsmItem::Joint(j)) = eval.asm_item(joint) else {
        return None;
    };
    if !j.kind.values().contains(&sel) {
        return None;
    }
    let state = eval
        .joint_state(joint)
        .or_else(|| design.joint_state(joint))?;
    state
        .values
        .iter()
        .find(|(v, _)| *v == sel)
        .map(|(_, x)| *x)
}

/// What a commit of one frame stores.
#[derive(Clone, Debug, Default, PartialEq)]
struct FrameMove {
    /// Some occurrence is more than [`SAME_PLACE`] from where it was before playing.
    away: bool,
    moves: Vec<(OccurrenceId, amg_core::Transform)>,
    states: Vec<(FeatureId, JointState)>,
}

/// The computed frames of a study (in memory only).
#[derive(Clone, Debug)]
pub struct Playback {
    /// The placements of every step `0..=steps`.
    pub frames: Vec<Arc<Placements>>,
    /// The steps that stopped short of their values, and why; ascending steps.
    pub stops: Vec<(u32, Stop)>,
    moved: Vec<FrameMove>,
    mode: DesignMode,
}

impl Playback {
    /// "Use this frame": the move to frame `i` with its joint states (`SetPendingPositions`,
    /// or `PlaceOccurrences` in Direct mode). `None` if the frame does not exist or moves
    /// nothing.
    pub fn command(&self, i: usize) -> Option<Command> {
        let m = self.moved.get(i)?;
        m.away
            .then(|| move_command(self.mode, m.moves.clone(), m.states.clone()))
    }

    /// The unwrapped values of `joint` in frame `i` (`None` if the study does not move it).
    pub fn joint_state(&self, i: usize, joint: FeatureId) -> Option<&JointState> {
        let m = self.moved.get(i)?;
        m.states.iter().find(|(f, _)| *f == joint).map(|(_, s)| s)
    }

    /// Why step `i` stopped short, if it did.
    pub fn stop(&self, i: u32) -> Option<&Stop> {
        self.stops.iter().find(|(s, _)| *s == i).map(|(_, w)| w)
    }
}

/// The drive sessions of a study: one per connected mechanism with driven joints.
fn sessions(
    design: &Design,
    eval: &Evaluated,
    tracks: &[EvalTrack],
) -> Result<Vec<AsmDrag>, AsmError> {
    let mut out: Vec<AsmDrag> = Vec::new();
    for t in tracks {
        let known = match eval.asm_item(t.joint) {
            Some(AsmItem::Joint(j)) => j.kind.values().contains(&t.value),
            _ => false,
        };
        if !known {
            return Err(AsmError::Study(
                "A driven joint of the study was deleted, suppressed or changed".to_owned(),
            ));
        }
        if !out.iter().any(|d| d.joints().any(|j| j == t.joint)) {
            out.push(AsmDrag::for_joint(design, eval, t.joint)?);
        }
    }
    Ok(out)
}

fn compute(
    ctx: &JobCtx,
    design: &Design,
    eval: &Evaluated,
    study: &MotionStudy,
    contact: Option<&dyn ContactCheck>,
) -> Result<Playback, AsmError> {
    let tracks = study.evaluate(design).map_err(AsmError::Study)?;
    let mut sessions = sessions(design, eval, &tracks)?;
    let base = eval.placements();
    let count = study.steps as usize + 1;
    let mut out = Playback {
        frames: Vec::with_capacity(count),
        stops: Vec::new(),
        moved: Vec::with_capacity(count),
        mode: design.meta().mode,
    };
    #[allow(clippy::cast_precision_loss, reason = "a progress fraction")]
    let part = 1.0 / count as f32;
    for step in 0..=study.steps {
        ctx.checkpoint()?;
        #[allow(clippy::cast_precision_loss, reason = "a progress fraction")]
        let done = step as f32 * part;
        ctx.progress(done);
        let targets: Vec<Drive> = tracks
            .iter()
            .map(|t| (t.joint, t.value, t.at(f64::from(step))))
            .collect();
        let before = contact.is_some().then(|| sessions.clone());
        let mut stopped = None;
        for s in &mut sessions {
            let frame = s.drive_to(&targets, &mut |f| {
                ctx.progress(done + f * part);
                !ctx.is_cancelled()
            })?;
            stopped = stopped.or(frame.stopped);
        }
        let collect = |sessions: &[AsmDrag]| {
            let mut m = FrameMove::default();
            for s in sessions {
                let (moves, states) = s.moved();
                m.moves.extend(moves);
                m.states.extend(states);
            }
            m.moves.sort_by_key(|(o, _)| *o);
            m.states.sort_by_key(|(f, _)| *f);
            // Frames are solved step by step, so one that ends where the parts already are
            // differs from there by rounding.
            m.away = m.moves.iter().any(|(o, t)| {
                base.local(*o)
                    .is_none_or(|b| !b.abs_diff_eq(*t, SAME_PLACE))
            });
            let placements = base.with_locals(&m.moves);
            (m, placements)
        };
        let (mut m, mut placements) = collect(&sessions);
        // Contact between any parts, also of different sessions: the step does not happen.
        if let (Some(check), Some(before)) = (contact, before)
            && let Some((a, b)) = check.penetrating(&placements)
        {
            sessions = before;
            (m, placements) = collect(&sessions);
            stopped = Some(Stop::Contact(a, b));
        }
        if let Some(why) = stopped {
            out.stops.push((step, why));
        }
        out.frames.push(Arc::new(placements));
        out.moved.push(m);
    }
    ctx.progress(1.0);
    Ok(out)
}

/// Computes every frame of `study` as a job (progress per step, cancellable).
///
/// The job fails with [`AsmError::Study`] when the study is invalid, an expression does not
/// evaluate or a driven joint is gone, and with the errors of [`AsmDrag::for_joint`].
pub fn play(
    jobs: &JobSystem,
    design: DesignSnapshot,
    eval: Arc<Evaluated>,
    study: MotionStudy,
    contact: Option<Arc<dyn ContactCheck>>,
) -> JobHandle<Playback, AsmError> {
    jobs.spawn_fn("Motion study", SpawnOptions::default(), move |ctx| {
        compute(ctx, &design, &eval, &study, contact.as_deref())
    })
}

/// Drives joint values as a job, for a drive too long for the UI thread (many turns, a large
/// mechanism): gives the session back with its frame.
pub fn drive(
    jobs: &JobSystem,
    mut session: AsmDrag,
    targets: Vec<Drive>,
) -> JobHandle<(AsmDrag, DragFrame), AsmError> {
    jobs.spawn_fn("Drive joints", SpawnOptions::default(), move |ctx| {
        let frame = session.drive_to(&targets, &mut |f| {
            ctx.progress(f);
            !ctx.is_cancelled()
        })?;
        Ok((session, frame))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_track_is_linear_between_keys_and_constant_outside() {
        let t = EvalTrack {
            joint: FeatureId(1),
            value: ValueSel::Rotation,
            keys: vec![(10.0, 1.0), (20.0, 3.0), (40.0, -1.0)],
        };
        for (s, v) in [
            (0.0, 1.0),
            (10.0, 1.0),
            (15.0, 2.0),
            (20.0, 3.0),
            (30.0, 1.0),
            (40.0, -1.0),
            (99.0, -1.0),
        ] {
            assert!((t.at(s) - v).abs() < 1e-15, "step {s}: {}", t.at(s));
        }
    }
}
