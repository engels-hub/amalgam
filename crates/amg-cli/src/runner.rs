//! Runs one command (or one step of it) on the job system: progress on stderr, Ctrl+C.
//!
//! The command is a job; the calling thread watches it. Cancelling is cooperative: the job's
//! token is cancelled and the writers remove their temporary files. A step that cannot be
//! interrupted (reading a `.amg`, the final write of a 3MF, an `fsync`) is abandoned after
//! [`ABANDON_AFTER`], so the process still ends quickly: [`Outcome::Abandoned`] tells the
//! caller to remove the temporary files itself ([`remove_temporaries`]) and exit.

use std::io::{IsTerminal, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant, SystemTime};

use amg_jobs::{CancelToken, JobCtx, JobError, JobState, JobSystem, Priority, SpawnOptions};

use crate::commands::Failure;

/// How long a cancelled job may take to stop before it is abandoned. With the poll interval
/// and the process exit this stays within the 500 ms of S18 SCR-05.
pub(crate) const ABANDON_AFTER: Duration = Duration::from_millis(300);
const POLL: Duration = Duration::from_millis(2);
const PROGRESS_EVERY: Duration = Duration::from_millis(100);

/// How a run ended.
#[derive(Debug)]
pub(crate) enum Outcome<T> {
    /// The job finished, successfully or not.
    Done(Result<T, Failure>),
    /// The job was cancelled and did not stop in time; it is still running.
    Abandoned,
}

/// Runs `work` as a job called `label` until it ends or `cancel` abandons it.
///
/// The job runs on the background pool: `work` may wait for a recompute on the interactive
/// pool (`amg_script::ops::export_in`).
pub(crate) fn run<T: Send + 'static>(
    jobs: &Arc<JobSystem>,
    label: &'static str,
    cancel: &CancelToken,
    work: impl FnOnce(&JobCtx) -> Result<T, Failure> + Send + 'static,
) -> Outcome<T> {
    let opts = SpawnOptions {
        priority: Priority::Background,
        ..SpawnOptions::default()
    };
    let mut handle = jobs.spawn_fn(label, opts, work);
    let mut progress = ProgressLine::new();
    let mut cancelled_at: Option<Instant> = None;
    let result = loop {
        if let Some(result) = handle.try_take() {
            break result;
        }
        match cancelled_at {
            None if cancel.is_cancelled() => {
                handle.cancel();
                cancelled_at = Some(Instant::now());
            }
            None => progress.update(jobs),
            Some(at) if at.elapsed() >= ABANDON_AFTER => {
                progress.finish();
                return Outcome::Abandoned;
            }
            Some(_) => {}
        }
        thread::sleep(POLL);
    };
    progress.finish();
    Outcome::Done(result.map_err(|e| match e {
        JobError::Cancelled => Failure::Cancelled,
        JobError::Panicked(message) => Failure::Panicked(message),
        JobError::Failed(e) => e,
    }))
}

/// Removes the `<file>.tmp` that an abandoned writer left next to each of `outputs`. A
/// temporary file older than `since` is not ours and stays.
pub(crate) fn remove_temporaries(outputs: &[PathBuf], since: SystemTime) {
    // File times are coarser than the system clock.
    let since = since.checked_sub(Duration::from_secs(1)).unwrap_or(since);
    for output in outputs {
        let tmp = temporary(output);
        let ours = std::fs::metadata(&tmp)
            .and_then(|m| m.modified())
            .is_ok_and(|t| t >= since);
        if ours && let Err(e) = std::fs::remove_file(&tmp) {
            tracing::warn!(path = %tmp.display(), error = %e, "cannot remove a temporary file");
        }
    }
}

/// The temporary name both `amg-doc` and `amg-io` write to before renaming.
fn temporary(output: &Path) -> PathBuf {
    let mut s = output.as_os_str().to_owned();
    s.push(".tmp");
    PathBuf::from(s)
}

/// `progress: <job>: <message> <percent>%` lines on stderr; one line rewritten in place on a
/// terminal.
struct ProgressLine {
    terminal: bool,
    last: String,
    at: Option<Instant>,
    width: usize,
}

impl ProgressLine {
    fn new() -> ProgressLine {
        ProgressLine {
            terminal: std::io::stderr().is_terminal(),
            last: String::new(),
            at: None,
            width: 0,
        }
    }

    /// Shows the youngest running job: while a recompute runs inside a command, that one.
    fn update(&mut self, jobs: &JobSystem) {
        if self.at.is_some_and(|t| t.elapsed() < PROGRESS_EVERY) {
            return;
        }
        let Some(line) = jobs
            .jobs()
            .into_iter()
            .rev()
            .find_map(|info| match info.state {
                JobState::Running(p) => {
                    let message = p.message.as_deref().unwrap_or("working");
                    Some(format!(
                        "progress: {}: {message} {:.0}%",
                        info.label,
                        f64::from(p.fraction) * 100.0
                    ))
                }
                _ => None,
            })
        else {
            return;
        };
        if line == self.last {
            return;
        }
        // A closed stderr must not stop the command.
        let mut err = std::io::stderr().lock();
        if self.terminal {
            let _ = write!(err, "\r{line:<width$}", width = self.width);
            self.width = line.chars().count();
        } else {
            let _ = writeln!(err, "{line}");
        }
        let _ = err.flush();
        self.last = line;
        self.at = Some(Instant::now());
    }

    /// Clears the rewritten line.
    fn finish(&mut self) {
        if self.terminal && self.width > 0 {
            let mut err = std::io::stderr().lock();
            let _ = write!(err, "\r{:width$}\r", "", width = self.width);
            let _ = err.flush();
            self.width = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use amg_jobs::JobSystemConfig;

    use super::*;

    fn jobs() -> Arc<JobSystem> {
        Arc::new(JobSystem::new(JobSystemConfig::default()).unwrap())
    }

    fn cancel_later(after: Duration) -> (CancelToken, thread::JoinHandle<Instant>) {
        let token = CancelToken::new();
        let remote = token.clone();
        let thread = thread::spawn(move || {
            thread::sleep(after);
            let at = Instant::now();
            remote.cancel();
            at
        });
        (token, thread)
    }

    #[test]
    fn a_cooperative_job_ends_as_cancelled() {
        let (token, canceller) = cancel_later(Duration::from_millis(30));
        let out = run::<()>(&jobs(), "polite", &token, |ctx| {
            loop {
                ctx.checkpoint()?;
                thread::sleep(Duration::from_millis(1));
            }
        });
        let latency = canceller.join().unwrap().elapsed();
        assert!(
            matches!(out, Outcome::Done(Err(Failure::Cancelled))),
            "{out:?}"
        );
        assert!(latency < ABANDON_AFTER, "{latency:?}");
    }

    #[test]
    fn a_job_that_ignores_cancel_is_abandoned_in_time() {
        let (token, canceller) = cancel_later(Duration::from_millis(30));
        // UI-30: dropping the last JobSystem handle joins its jobs, so keep it alive past the
        // measurement and don't wait for the stubborn job at the end (the CLI itself leaves
        // through `process::exit` after an abandon).
        let js = jobs();
        js.set_drop_timeout(Duration::ZERO);
        let out = run(&js, "stubborn", &token, |_| {
            thread::sleep(Duration::from_secs(3));
            Ok(())
        });
        let latency = canceller.join().unwrap().elapsed();
        eprintln!("[abandon] returned {latency:?} after cancel");
        assert!(matches!(out, Outcome::Abandoned), "{out:?}");
        assert!(latency < Duration::from_millis(450), "{latency:?}");
    }

    #[test]
    fn a_job_that_finishes_despite_a_cancel_reports_its_result() {
        let (token, canceller) = cancel_later(Duration::from_millis(10));
        let out = run(&jobs(), "nearly done", &token, |_| {
            thread::sleep(Duration::from_millis(60));
            Ok(7)
        });
        canceller.join().unwrap();
        assert!(matches!(out, Outcome::Done(Ok(7))), "{out:?}");
    }

    #[test]
    fn only_new_temporaries_are_removed() {
        let dir = tempfile::tempdir().unwrap();
        let ours = dir.path().join("a.stl");
        let stale = dir.path().join("b.stl");
        let kept = std::fs::File::create(temporary(&stale)).unwrap();
        kept.set_modified(SystemTime::now() - Duration::from_secs(3600))
            .unwrap();
        drop(kept);
        let start = SystemTime::now();
        std::fs::write(temporary(&ours), b"half").unwrap();
        remove_temporaries(&[ours.clone(), stale.clone()], start);
        assert!(!temporary(&ours).exists());
        assert!(temporary(&stale).exists());
    }
}
