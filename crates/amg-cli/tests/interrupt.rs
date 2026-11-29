//! SCR-05 Done-when 4: Ctrl+C (`CTRL_BREAK` on Windows, `SIGINT` elsewhere) ends `amg-cli`
//! with exit code 130 within 500 ms and leaves no partial output file.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers; a failure is a test failure"
)]

mod common;

use std::ffi::OsStr;
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, ExitStatus, Stdio};
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};

use amg_doc::testing::TestSlow;
use amg_doc::{Document, Expr, FeatureBox};
use common::fixtures;

const BUDGET: Duration = Duration::from_millis(500);
/// Everything that is not under test (building up to the interrupt) must end within this.
const PATIENCE: Duration = Duration::from_secs(120);

/// A child in its own process group, so that the interrupt reaches it alone.
fn spawn(dir: &Path, args: &[&OsStr]) -> Child {
    let mut c = Command::new(env!("CARGO_BIN_EXE_amg-cli"));
    c.args(args)
        .env("AMG_LOG_DIR", dir.join("logs"))
        .env_remove("AMG_LOG")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NEW_PROCESS_GROUP: u32 = 0x0000_0200;
        console::ensure();
        c.creation_flags(CREATE_NEW_PROCESS_GROUP);
    }
    c.spawn().unwrap()
}

#[cfg(windows)]
mod console {
    #![allow(unsafe_code, reason = "test-only Win32 calls to send a console event")]

    use windows_sys::Win32::System::Console::{
        AllocConsole, CTRL_BREAK_EVENT, GenerateConsoleCtrlEvent, GetConsoleCP,
    };

    /// A console event only reaches processes of the sender's console, so there must be one.
    pub fn ensure() {
        // SAFETY: neither call takes arguments; AllocConsole fails harmlessly if there is
        // already a console.
        unsafe {
            if GetConsoleCP() == 0 {
                AllocConsole();
            }
        }
    }

    pub fn interrupt(process_group: u32) {
        // SAFETY: takes two integers. The group is the child's own (it was created with
        // CREATE_NEW_PROCESS_GROUP and still runs), so nothing else gets the event.
        let ok = unsafe { GenerateConsoleCtrlEvent(CTRL_BREAK_EVENT, process_group) };
        assert_ne!(
            ok,
            0,
            "GenerateConsoleCtrlEvent: {}",
            std::io::Error::last_os_error()
        );
    }
}

fn interrupt(child: &Child) {
    #[cfg(windows)]
    console::interrupt(child.id());
    #[cfg(not(windows))]
    assert!(
        Command::new("kill")
            .args(["-INT", &child.id().to_string()])
            .status()
            .unwrap()
            .success()
    );
}

/// The lines of the child's standard error, as they come.
fn stderr_lines(child: &mut Child) -> mpsc::Receiver<String> {
    let err = child.stderr.take().unwrap();
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        for line in BufReader::new(err).lines().map_while(Result::ok) {
            if tx.send(line).is_err() {
                break;
            }
        }
    });
    rx
}

struct Interrupted {
    status: ExitStatus,
    latency: Duration,
    stdout: String,
}

/// Interrupts the child and waits for it to end.
fn interrupt_and_wait(mut child: Child) -> Interrupted {
    let sent = Instant::now();
    interrupt(&child);
    let status = loop {
        if let Some(status) = child.try_wait().unwrap() {
            break status;
        }
        if sent.elapsed() > Duration::from_secs(20) {
            child.kill().unwrap();
            panic!("the interrupted child did not end");
        }
        thread::sleep(Duration::from_millis(1));
    };
    let latency = sent.elapsed();
    let mut stdout = String::new();
    child
        .stdout
        .take()
        .unwrap()
        .read_to_string(&mut stdout)
        .unwrap();
    Interrupted {
        status,
        latency,
        stdout,
    }
}

/// Waits until `ready` is true while the child runs.
fn wait_for(child: &mut Child, what: &str, mut ready: impl FnMut() -> bool) {
    let start = Instant::now();
    while !ready() {
        let ended = child.try_wait().unwrap();
        if ended.is_some() || start.elapsed() > PATIENCE {
            let _ = child.kill();
            panic!("no {what}; the child ended with {ended:?}");
        }
        thread::sleep(Duration::from_millis(1));
    }
}

fn temporary(path: &Path) -> PathBuf {
    let mut s = path.as_os_str().to_owned();
    s.push(".tmp");
    PathBuf::from(s)
}

/// A design whose one mesh takes a while to write: 4 M triangles, a 200 MB STL.
fn big_design(dir: &Path) -> PathBuf {
    amg_script::link().unwrap();
    let mut doc = Document::new("big");
    let root = doc.design().root();
    fixtures::insert(&mut doc, root, "torus", common::torus(2000, 1000));
    fixtures::save(&doc, dir, "big")
}

#[test]
fn interrupting_a_slow_export_exits_130_and_leaves_no_partial_file() {
    // Hundreds of MB: beside the build output, not on the system's temporary drive.
    let dir = tempfile::tempdir_in(env!("CARGO_TARGET_TMPDIR")).unwrap();
    let design = big_design(dir.path());
    let out = dir.path().join("big.stl");
    // First into a new file, then over an existing one.
    for existing in [None, Some(b"the previous export".as_slice())] {
        if let Some(bytes) = existing {
            std::fs::write(&out, bytes).unwrap();
        }
        let args = [
            OsStr::new("export"),
            design.as_os_str(),
            OsStr::new("-o"),
            out.as_os_str(),
            OsStr::new("--json"),
        ];
        let mut child = spawn(dir.path(), &args);
        let lines = stderr_lines(&mut child);
        // The writer is at work once its temporary file exists.
        let tmp = temporary(&out);
        wait_for(&mut child, "temporary output file", || tmp.exists());
        let end = interrupt_and_wait(child);
        let err: Vec<String> = lines.iter().collect();
        eprintln!(
            "[interrupt] export: exit {:?} after {:?}",
            end.status.code(),
            end.latency
        );
        assert_eq!(end.status.code(), Some(130), "{err:#?}");
        assert!(end.latency < BUDGET, "{:?}", end.latency);
        assert_eq!(end.stdout, "");
        assert!(err.iter().any(|l| l.ends_with("cancelled")), "{err:#?}");
        assert!(!tmp.exists(), "temporary file left behind");
        assert_eq!(std::fs::read(&out).ok().as_deref(), existing);
    }
}

#[test]
fn interrupting_a_slow_recompute_exits_130_and_keeps_the_file() {
    let dir = tempfile::tempdir().unwrap();
    let mut doc = fixtures::mesh_only();
    let slow = FeatureBox::new(TestSlow {
        ms: Expr::Inline("60000".into()),
        tag: 0,
        panic: false,
    });
    fixtures::add_feature(&mut doc, slow, "sleeper");
    let design = fixtures::save(&doc, dir.path(), "slow");
    let before = std::fs::read(&design).unwrap();
    let args = [
        OsStr::new("recompute"),
        design.as_os_str(),
        OsStr::new("--save"),
        OsStr::new("--json"),
    ];
    let mut child = spawn(dir.path(), &args);
    let lines = stderr_lines(&mut child);
    let mut seen = Vec::new();
    // 67 %: the third of three features, the slow one, is computing.
    wait_for(&mut child, "progress of the slow feature", || {
        seen.extend(lines.try_iter());
        seen.iter()
            .any(|l: &String| l.starts_with("progress: Recompute: ") && l.ends_with(" 67%"))
    });
    let end = interrupt_and_wait(child);
    eprintln!(
        "[interrupt] recompute: exit {:?} after {:?}",
        end.status.code(),
        end.latency
    );
    assert_eq!(end.status.code(), Some(130));
    assert!(end.latency < BUDGET, "{:?}", end.latency);
    assert_eq!(end.stdout, "");
    assert!(!temporary(&design).exists());
    assert_eq!(std::fs::read(&design).unwrap(), before);
}

/// SCR-08: Ctrl+C during `kernel harness` (here: a case that never answers) exits 130 and
/// writes no report.
#[test]
fn interrupting_the_kernel_harness_exits_130_and_writes_no_report() {
    let dir = tempfile::tempdir().unwrap();
    let report = dir.path().join("report.json");
    let case = "fillet/synthetic/prism_vertical_edges-0000";
    let args = [
        "kernel",
        "harness",
        "--json",
        "--id",
        case,
        "--inject-hang",
        case,
        "--report",
    ];
    let mut args: Vec<&OsStr> = args.iter().map(OsStr::new).collect();
    args.push(report.as_os_str());
    let mut child = spawn(dir.path(), &args);
    let lines = stderr_lines(&mut child);
    let mut seen = Vec::new();
    wait_for(&mut child, "progress of the harness", || {
        seen.extend(lines.try_iter());
        seen.iter()
            .any(|l: &String| l.starts_with("progress: kernel harness: running 1 cases"))
    });
    // Long enough for the worker to be inside the case.
    thread::sleep(Duration::from_millis(500));
    let end = interrupt_and_wait(child);
    eprintln!(
        "[interrupt] kernel harness: exit {:?} after {:?}",
        end.status.code(),
        end.latency
    );
    assert_eq!(end.status.code(), Some(130));
    assert!(end.latency < BUDGET, "{:?}", end.latency);
    assert_eq!(end.stdout, "");
    assert!(!report.exists());
}
