//! Busy feedback (UI-29, spec §14): one shared spinner, a grace gate so instant work does not
//! flicker, and the status bar's activity summary.
//!
//! Rule (owner, 2026-12-01): any operation that can take more than about 100 ms runs as an
//! `amg-jobs` job and shows a spinner or a progress bar, in its dialog, on the OK button or in
//! the status bar, so the user can see the program is working.
//!
//! - [`spinner`] / [`busy_label`]: the one spinner every dialog uses (AccessKit role
//!   `ProgressIndicator`, labelled, so kittest and screen readers find it).
//! - [`BusyGate`]: shows feedback only after the work has been busy for [`BUSY_GRACE`], and asks
//!   for exactly one repaint when the grace ends. Idle, it requests nothing (the idle app stays
//!   idle).
//! - [`Activity`]: what the status-bar indicator shows (newest job label, progress if known).

use std::time::{Duration, Instant};

use amg_doc::RecomputeStatus;
use amg_jobs::{JobInfo, JobState};

/// How long work must run before busy feedback appears (so instant work does not flicker).
pub const BUSY_GRACE: Duration = Duration::from_millis(150);

/// Repaint period of a determinate progress bar (progress has no notifier).
pub const PROGRESS_REFRESH: Duration = Duration::from_millis(50);

/// The accessible label of the shared spinner when the caller gives none.
pub const SPINNER_LABEL: &str = "Working";

/// The text of a feature dialog's OK button while its preview computes.
pub const COMPUTING_OK: &str = "Computing…";

/// The shared spinner, labelled [`SPINNER_LABEL`] for AccessKit.
pub fn spinner(ui: &mut egui::Ui) -> egui::Response {
    spinner_labeled(ui, SPINNER_LABEL)
}

/// The shared spinner with its own accessible label. It repaints while it is shown (egui's
/// spinner animates), so draw it only while the work runs.
pub fn spinner_labeled(ui: &mut egui::Ui, label: &str) -> egui::Response {
    let r = ui.add(egui::Spinner::new());
    let enabled = ui.is_enabled();
    r.widget_info(|| {
        egui::WidgetInfo::labeled(egui::WidgetType::ProgressIndicator, enabled, label)
    });
    r
}

/// A spinner followed by `text` (`Computing preview…`, `Analysing…`).
pub fn busy_label(ui: &mut egui::Ui, text: &str) -> egui::Response {
    ui.horizontal(|ui| {
        spinner(ui);
        ui.label(text);
    })
    .response
}

/// Debounces a busy flag: feedback shows once the work has been busy for the grace period.
#[derive(Clone, Debug)]
pub struct BusyGate {
    grace: Duration,
    since: Option<Instant>,
}

impl Default for BusyGate {
    fn default() -> Self {
        BusyGate::new(BUSY_GRACE)
    }
}

/// What [`BusyGate::update`] decided.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct GateState {
    /// Show the busy feedback this frame.
    pub visible: bool,
    /// Busy but still in the grace period: wake the UI after this long.
    pub wake_after: Option<Duration>,
}

impl BusyGate {
    /// A gate with the given grace period.
    pub fn new(grace: Duration) -> BusyGate {
        BusyGate { grace, since: None }
    }

    /// The grace period.
    pub fn grace(&self) -> Duration {
        self.grace
    }

    /// Feeds this frame's busy flag at `now`.
    pub fn update(&mut self, busy: bool, now: Instant) -> GateState {
        if !busy {
            self.since = None;
            return GateState {
                visible: false,
                wake_after: None,
            };
        }
        let since = *self.since.get_or_insert(now);
        let elapsed = now.saturating_duration_since(since);
        if elapsed >= self.grace {
            GateState {
                visible: true,
                wake_after: None,
            }
        } else {
            GateState {
                visible: false,
                wake_after: Some(self.grace - elapsed),
            }
        }
    }

    /// [`update`](Self::update) at `Instant::now()`; asks `ctx` for the repaint at the end of
    /// the grace period. Returns whether to show the feedback.
    pub fn show(&mut self, ctx: &egui::Context, busy: bool) -> bool {
        let st = self.update(busy, Instant::now());
        if let Some(d) = st.wake_after {
            ctx.request_repaint_after(d);
        }
        st.visible
    }

    /// When the current busy period started (`None` while idle).
    pub fn busy_since(&self) -> Option<Instant> {
        self.since
    }
}

/// What the status-bar activity indicator shows.
#[derive(Clone, Debug, PartialEq)]
pub struct Activity {
    /// Label of the newest running or queued root job (else "Recomputing").
    pub label: String,
    /// Progress of that job in `[0, 1]` when it reported any (a determinate bar), else `None`
    /// (a spinner).
    pub progress: Option<f32>,
    /// Unfinished jobs.
    pub jobs: usize,
}

impl Activity {
    /// The summary of the unfinished `jobs` and the active document's recompute; `None` when
    /// nothing runs.
    pub fn of(jobs: &[JobInfo], recompute: &RecomputeStatus) -> Option<Activity> {
        let roots = jobs
            .iter()
            .filter(|i| i.parent.is_none_or(|p| !jobs.iter().any(|o| o.id == p)));
        let newest = roots.max_by_key(|i| (i.created, i.id.0));
        match newest {
            Some(info) => {
                let progress = match &info.state {
                    JobState::Running(p) if p.fraction > 0.0 => Some(p.fraction.clamp(0.0, 1.0)),
                    _ => None,
                };
                Some(Activity {
                    label: info.label.to_string(),
                    progress,
                    jobs: jobs.len(),
                })
            }
            None => match recompute {
                RecomputeStatus::Running { progress, .. } => Some(Activity {
                    label: "Recomputing".to_owned(),
                    progress: (*progress > 0.0).then_some(progress.clamp(0.0, 1.0)),
                    jobs: 0,
                }),
                _ => None,
            },
        }
    }

    /// The text of the determinate bar (`42 %`).
    pub fn percent_text(fraction: f32) -> String {
        format!("{:.0} %", fraction * 100.0)
    }
}

/// The accessible label of the status-bar indicator (a click target that opens the job panel).
pub fn indicator_label(a: &Activity) -> String {
    format!("Busy: {}", a.label)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_gate_shows_after_the_grace_and_hides_at_once() {
        let mut g = BusyGate::default();
        let t0 = Instant::now();
        assert_eq!(
            g.update(false, t0),
            GateState {
                visible: false,
                wake_after: None
            }
        );
        let s = g.update(true, t0);
        assert!(!s.visible);
        assert_eq!(s.wake_after, Some(BUSY_GRACE));
        let s = g.update(true, t0 + Duration::from_millis(100));
        assert!(!s.visible);
        assert_eq!(s.wake_after, Some(Duration::from_millis(50)));
        assert!(g.update(true, t0 + BUSY_GRACE).visible);
        assert!(!g.update(false, t0 + Duration::from_millis(400)).visible);
        assert_eq!(g.busy_since(), None);
        // A new busy period starts its own grace.
        assert!(!g.update(true, t0 + Duration::from_millis(500)).visible);
    }

    #[test]
    fn instant_work_never_shows() {
        let mut g = BusyGate::default();
        let t0 = Instant::now();
        for ms in [0, 20, 60, 149] {
            assert!(!g.update(true, t0 + Duration::from_millis(ms)).visible);
        }
        assert!(!g.update(false, t0 + Duration::from_millis(149)).visible);
    }

    #[test]
    fn idle_recompute_is_no_activity() {
        assert_eq!(Activity::of(&[], &RecomputeStatus::Idle), None);
        assert_eq!(Activity::of(&[], &RecomputeStatus::Stale), None);
        let a = Activity::of(
            &[],
            &RecomputeStatus::Running {
                progress: 0.25,
                message: None,
            },
        )
        .expect("running");
        assert_eq!(a.progress, Some(0.25));
        assert_eq!(Activity::percent_text(0.424), "42 %");
        assert_eq!(indicator_label(&a), "Busy: Recomputing");
    }
}
