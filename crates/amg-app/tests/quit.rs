//! UI-30 Done-when 2: quitting the real app while a job runs ends within 2 s, with exit code 0
//! and no crash dump.
//!
//! The app is started with `--exit-after-first-frame` (its first frame asks the window to
//! close, as the close button does) and a job that is running at that moment:
//! - `--busy-job`: honours cancel; the quit cancels it and closes at once.
//! - `--stuck-job`: ignores cancel, like an uncancellable OCCT call. The window closes after
//!   `QUIT_GRACE`, `main` waits `QUIT_HOST_WAIT`, then ends the process without static
//!   teardown (a job inside OCCT would crash there, 0xC0000005).
//!
//! Needs a GPU and a desktop session (the real window); without one the app fails to start and
//! the test prints SKIP. Logs and crash dumps go to a temporary `AMG_LOG_DIR`; crash recovery
//! is off. Like the UI-02 start-up measurement, the app loads and saves the user's dock layout.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::print_stdout,
    clippy::print_stderr,
    missing_docs,
    reason = "test code; the measurements go to the test log"
)]

use std::io::{BufRead as _, BufReader};
use std::path::PathBuf;
use std::process::{Command, ExitStatus, Stdio};
use std::time::{Duration, Instant};

/// Done-when 2.
const BUDGET: Duration = Duration::from_secs(2);

struct Run {
    status: ExitStatus,
    /// From the first frame (the close request) to the process exit.
    quit: Duration,
    lines: Vec<String>,
    dumps: Vec<PathBuf>,
}

/// Runs the app with `flag MS`; `None` (SKIP) if it could not open its window.
fn run(flag: &str) -> Option<Run> {
    let dir = std::env::temp_dir().join(format!(
        "amg-ui30-quit-{}-{}",
        std::process::id(),
        flag.trim_start_matches('-')
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let mut child = Command::new(env!("CARGO_BIN_EXE_amg-app"))
        .args(["--exit-after-first-frame", "--no-recovery", flag, "30000"])
        .env("AMG_LOG_DIR", &dir)
        .env("AMG_LOG", "info")
        .stdout(Stdio::null())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut first = None;
    let mut lines = Vec::new();
    for line in BufReader::new(child.stderr.take().unwrap())
        .lines()
        .map_while(Result::ok)
    {
        if first.is_none() && line.contains("first interactive frame") {
            first = Some(Instant::now());
        }
        lines.push(line);
    }
    let status = child.wait().unwrap();
    let end = Instant::now();
    let dumps: Vec<PathBuf> = walk(&dir)
        .into_iter()
        .filter(|p| p.extension().is_some_and(|e| e == "dmp"))
        .collect();
    let _ = std::fs::remove_dir_all(&dir);
    let Some(first) = first else {
        assert!(
            !status.success(),
            "the app exited without a first frame:\n{}",
            lines.join("\n")
        );
        eprintln!(
            "SKIP: the app could not open its window ({status}):\n{}",
            lines.join("\n")
        );
        return None;
    };
    Some(Run {
        status,
        quit: end - first,
        lines,
        dumps,
    })
}

fn walk(dir: &std::path::Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    if let Ok(rd) = std::fs::read_dir(dir) {
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                out.extend(walk(&p));
            } else {
                out.push(p);
            }
        }
    }
    out
}

fn logged(run: &Run, text: &str) -> bool {
    run.lines.iter().any(|l| l.contains(text))
}

fn check(run: &Run, name: &str) {
    println!(
        "UI-30 app quit with a {name} job: {:.0} ms from the close request to the exit, {}",
        run.quit.as_secs_f64() * 1e3,
        run.status
    );
    assert!(
        run.status.success(),
        "{name}: {}\n{}",
        run.status,
        run.lines.join("\n")
    );
    assert!(run.dumps.is_empty(), "{name}: crash dumps {:?}", run.dumps);
    assert!(
        run.quit < BUDGET,
        "{name}: the quit took {:?}\n{}",
        run.quit,
        run.lines.join("\n")
    );
    assert!(
        logged(run, "quit: cancelling running jobs"),
        "{name}: the quit cancelled the job\n{}",
        run.lines.join("\n")
    );
}

#[test]
fn quitting_with_a_running_job_ends_within_2_s_without_a_crash_dump() {
    let Some(busy) = run("--busy-job") else {
        return;
    };
    check(&busy, "cancellable");
    assert!(
        logged(&busy, "quit: jobs stopped"),
        "{}",
        busy.lines.join("\n")
    );
    assert!(logged(&busy, "exit: every job stopped"));

    let stuck = run("--stuck-job").expect("the window opened a moment ago");
    check(&stuck, "stuck");
    assert!(logged(&stuck, "quit: jobs still running; closing anyway"));
    assert!(
        logged(&stuck, "ending the process without static teardown"),
        "{}",
        stuck.lines.join("\n")
    );
}
