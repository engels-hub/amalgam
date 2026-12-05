//! `amg-cli run <script.py> [-- args]` (S18 SCR-11): runs a Python script in CPython embedded
//! in this process, with the `amalgam` module built in (no wheel needed).
//!
//! - The script runs as `__main__` (`runpy.run_path`), `sys.argv` is `[script, *args]` and the
//!   script's folder is first on `sys.path`, as with `python script.py`.
//! - Standard output and error are the script's own; nothing else is printed unless it fails.
//! - Exit codes: 0 when the script returns; the code of `sys.exit(n)`; 1 for an uncaught
//!   exception (traceback on stderr), a missing script or a build without Python; 130 for
//!   Ctrl+C / Ctrl+Break (`KeyboardInterrupt`, traceback on stderr).
//! - Ctrl+C and Ctrl+Break raise `KeyboardInterrupt` in the script through Python's own signal
//!   handling; long `amalgam` calls poll for it and cancel their work (SCR-01).
//!
//! Needs the cargo feature `python`, which links python3.dll (pyo3 `abi3-py312`): any
//! CPython >= 3.12 on the DLL search path. The S18 plan to delay-load python3.dll does not
//! work with pyo3 (it imports data symbols such as `PyType_Type`, which cannot be
//! delay-loaded), so without the feature `run` explains how to get it.

use std::path::PathBuf;
use std::process::ExitCode;

use clap::Args;

use crate::commands::EXIT_ERROR;

#[derive(Debug, Args)]
pub(crate) struct RunArgs {
    /// The Python script (`.py`).
    script: PathBuf,
    /// Arguments for the script (`sys.argv[1:]`), after `--`.
    #[arg(last = true, value_name = "ARGS")]
    args: Vec<String>,
}

/// Runs the script and returns the process exit code.
pub(crate) fn run(args: RunArgs) -> ExitCode {
    let script = match std::path::absolute(&args.script) {
        Ok(p) if p.is_file() => p,
        Ok(p) => {
            eprintln!("error: cannot open script {}: no such file", p.display());
            return ExitCode::from(EXIT_ERROR);
        }
        Err(e) => {
            eprintln!("error: cannot open script {}: {e}", args.script.display());
            return ExitCode::from(EXIT_ERROR);
        }
    };
    tracing::info!(script = %script.display(), args = ?args.args, "amg-cli run");
    embedded::run(&script, &args.args)
}

#[cfg(not(feature = "python"))]
mod embedded {
    use std::path::Path;
    use std::process::ExitCode;

    use super::EXIT_ERROR;

    pub(super) fn run(_script: &Path, _args: &[String]) -> ExitCode {
        eprintln!(
            "error: this amg-cli was built without Python; rebuild it with `--features python` \
             (needs CPython >= 3.12)"
        );
        ExitCode::from(EXIT_ERROR)
    }
}

#[cfg(feature = "python")]
mod embedded {
    use std::path::Path;
    use std::process::ExitCode;

    use pyo3::exceptions::{PyKeyboardInterrupt, PySystemExit};
    use pyo3::prelude::*;
    use pyo3::types::{PyDict, PyInt, PyList, PyTraceback};

    use crate::commands::{EXIT_CANCELLED, EXIT_ERROR};

    pub(super) fn run(script: &Path, args: &[String]) -> ExitCode {
        Python::initialize();
        Python::attach(|py| {
            let code = match run_script(py, script, args) {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => exit_code(py, &e),
            };
            flush(py);
            code
        })
    }

    /// Sets up `sys` and the signal handlers, then runs the script as `__main__`.
    fn run_script(py: Python<'_>, script: &Path, args: &[String]) -> PyResult<()> {
        amg_script::py::install_embedded(py)?;
        let sys = py.import("sys")?;
        let path = script.to_string_lossy().into_owned();
        let argv = PyList::new(
            py,
            std::iter::once(path.clone()).chain(args.iter().cloned()),
        )?;
        sys.setattr("argv", argv)?;
        if let Some(dir) = script.parent() {
            sys.getattr("path")?
                .call_method1("insert", (0, dir.to_string_lossy().into_owned()))?;
        }
        // CPython embedded through pyo3 starts without signal handlers. Ctrl+C (SIGINT) and,
        // on Windows, Ctrl+Break (SIGBREAK) raise KeyboardInterrupt, as in `python`.
        let signal = py.import("signal")?;
        let handler = signal.getattr("default_int_handler")?;
        signal.call_method1("signal", (signal.getattr("SIGINT")?, &handler))?;
        if let Ok(brk) = signal.getattr("SIGBREAK") {
            signal.call_method1("signal", (brk, &handler))?;
        }
        let kwargs = PyDict::new(py);
        kwargs.set_item("run_name", "__main__")?;
        py.import("runpy")?
            .call_method("run_path", (path,), Some(&kwargs))?;
        Ok(())
    }

    /// The exit code of a script that raised `e`; prints the traceback except for `SystemExit`.
    fn exit_code(py: Python<'_>, e: &PyErr) -> ExitCode {
        if e.is_instance_of::<PySystemExit>(py) {
            return system_exit(py, e);
        }
        let interrupted = e.is_instance_of::<PyKeyboardInterrupt>(py);
        e.set_traceback(py, script_frames(py, e));
        e.print(py);
        if interrupted {
            ExitCode::from(EXIT_CANCELLED)
        } else {
            ExitCode::from(EXIT_ERROR)
        }
    }

    /// The traceback from the first frame that is not `runpy`'s, so that it starts at the
    /// script as with `python script.py`.
    fn script_frames<'py>(py: Python<'py>, e: &PyErr) -> Option<Bound<'py, PyTraceback>> {
        let mut tb = e.traceback(py);
        while let Some(t) = &tb {
            let file: Option<String> = t
                .getattr("tb_frame")
                .and_then(|f| f.getattr("f_code"))
                .and_then(|c| c.getattr("co_filename"))
                .and_then(|n| n.extract())
                .ok();
            let runner = file.is_some_and(|f| f == "<frozen runpy>" || f.ends_with("runpy.py"));
            if !runner {
                break;
            }
            tb = t
                .getattr("tb_next")
                .ok()
                .and_then(|n| n.cast_into::<PyTraceback>().ok());
        }
        tb
    }

    /// `sys.exit(code)`: `None` is 0, an int is itself (1 outside 0..=255), anything else is
    /// printed to stderr and gives 1, as in `python`.
    fn system_exit(py: Python<'_>, e: &PyErr) -> ExitCode {
        let code = e.value(py).getattr("code").ok();
        match code {
            None => ExitCode::SUCCESS,
            Some(c) if c.is_none() => ExitCode::SUCCESS,
            Some(c) if c.is_instance_of::<PyInt>() => {
                let n: i64 = c.extract().unwrap_or(1);
                ExitCode::from(u8::try_from(n).unwrap_or(EXIT_ERROR))
            }
            Some(c) => {
                let text = c.str().map_or_else(|_| String::new(), |s| s.to_string());
                eprintln!("{text}");
                ExitCode::from(EXIT_ERROR)
            }
        }
    }

    /// Python buffers `sys.stdout` when it is not a terminal: flush before the process ends.
    fn flush(py: Python<'_>) {
        if let Ok(sys) = py.import("sys") {
            for name in ["stdout", "stderr"] {
                if let Ok(stream) = sys.getattr(name)
                    && !stream.is_none()
                {
                    let _ = stream.call_method0("flush");
                }
            }
        }
    }
}
