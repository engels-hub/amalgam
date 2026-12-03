//! Rust work with the GIL released and Ctrl+C polling (S18 note §3.3, wheel).

use std::sync::{Arc, OnceLock};
use std::time::Duration;

use amg_jobs::{CancelToken, JobSystem, JobSystemConfig};
use pyo3::prelude::*;

use super::errors::{AmalgamError, to_pyerr};
use crate::ScriptError;

/// How often a waiting call takes the GIL to run signal handlers.
const POLL: Duration = Duration::from_millis(50);

/// The process-wide job system of the module, started on first use (not at import).
pub(crate) fn jobs() -> PyResult<Arc<JobSystem>> {
    static JOBS: OnceLock<Result<Arc<JobSystem>, String>> = OnceLock::new();
    JOBS.get_or_init(|| {
        JobSystem::new(JobSystemConfig::default())
            .map(Arc::new)
            .map_err(|e| format!("cannot start the job system: {e}"))
    })
    .clone()
    .map_err(AmalgamError::new_err)
}

/// Runs `work` on a scoped thread with the GIL released. Every 50 ms the calling thread takes
/// the GIL and runs Python's signal handlers (`PyErr_CheckSignals`); if one raises (Ctrl+C:
/// `KeyboardInterrupt`), the work's [`CancelToken`] is cancelled, the work is waited for and
/// the handler's exception is returned. A [`ScriptError`] from the work becomes its Python
/// exception; a panic in the work is resumed (pyo3 turns it into `PanicException`).
///
/// Signal handlers only run on Python's main thread; on other threads this just waits.
pub(crate) fn run<T, F>(py: Python<'_>, work: F) -> PyResult<T>
where
    T: Send,
    F: FnOnce(&CancelToken) -> Result<T, ScriptError> + Send,
{
    let cancel = CancelToken::new();
    let result = std::thread::scope(|s| {
        let waiter = std::thread::current();
        let token = cancel.clone();
        let handle = s.spawn(move || {
            let r = work(&token);
            waiter.unpark();
            r
        });
        let mut interrupted = None;
        while !handle.is_finished() {
            py.detach(|| std::thread::park_timeout(POLL));
            if handle.is_finished() {
                break;
            }
            if let Err(e) = py.check_signals() {
                cancel.cancel();
                interrupted = Some(e);
                break;
            }
        }
        let joined = py.detach(move || handle.join());
        (interrupted, joined)
    });
    match result {
        (Some(e), _) => Err(e),
        (None, Ok(r)) => r.map_err(|e| to_pyerr(py, &e)),
        (None, Err(panic)) => std::panic::resume_unwind(panic),
    }
}
