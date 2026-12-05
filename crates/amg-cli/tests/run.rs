//! S18 SCR-11 Done-when 2: `amg-cli run <script.py> [-- args]` exits 1 with the traceback on
//! stderr for a raising script and 130 on Ctrl+C (`CTRL_BREAK` to the child on Windows, as the
//! SCR-05 interrupt test), also while the script waits for a long recompute in Rust.
//!
//! Needs the feature `python` (and a CPython >= 3.12 on PATH); without it `run` refuses with
//! exit code 1, which is tested too.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::print_stderr,
    reason = "test helpers; a failure is a test failure"
)]

mod scripts_common;

use std::path::{Path, PathBuf};
use std::process::Output;

use scripts_common::run_script;

fn text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

/// `name` with `source` in `dir`.
fn script(dir: &Path, name: &str, source: &str) -> PathBuf {
    let path = dir.join(name);
    std::fs::write(&path, source).unwrap();
    path
}

fn run(dir: &Path, source: &str, args: &[&str]) -> Output {
    let s = script(dir, "script.py", source);
    let args: Vec<String> = args.iter().map(|a| (*a).to_owned()).collect();
    run_script(&s, &args, dir)
}

#[test]
fn a_missing_script_exits_1() {
    let dir = tempfile::tempdir().unwrap();
    let o = run_script(&dir.path().join("nope.py"), &[], dir.path());
    assert_eq!(o.status.code(), Some(1));
    assert!(
        text(&o.stderr).contains("cannot open script"),
        "{}",
        text(&o.stderr)
    );
    assert!(o.stdout.is_empty());
}

#[cfg(not(feature = "python"))]
#[test]
fn without_python_run_explains_and_exits_1() {
    let dir = tempfile::tempdir().unwrap();
    let o = run(dir.path(), "print('hello')\n", &[]);
    assert_eq!(o.status.code(), Some(1));
    assert!(
        text(&o.stderr).contains("without Python"),
        "{}",
        text(&o.stderr)
    );
    assert!(o.stdout.is_empty());
}

#[cfg(feature = "python")]
mod python {
    use std::io::{BufRead, BufReader};
    use std::process::Child;
    use std::sync::mpsc;
    use std::thread;
    use std::time::{Duration, Instant};

    use super::scripts_common::run_command;
    use super::*;

    #[test]
    fn a_script_gets_its_arguments_the_module_and_its_folder_on_the_path() {
        let dir = tempfile::tempdir().unwrap();
        script(dir.path(), "helper.py", "VALUE = 7\n");
        let o = run(
            dir.path(),
            "import sys, amalgam, helper\n\
             print(sys.argv[1:], helper.VALUE, amalgam.api_level, __name__)\n\
             d = amalgam.new('x')\n\
             d.params.add('w', '10 mm')\n\
             print(d.params['w'].value)\n",
            &["a", "--b", "c d"],
        );
        assert!(o.status.success(), "{}", text(&o.stderr));
        assert_eq!(
            text(&o.stdout).replace("\r\n", "\n"),
            "['a', '--b', 'c d'] 7 1 __main__\n10.0\n"
        );
        assert!(o.stderr.is_empty(), "{}", text(&o.stderr));
    }

    #[test]
    fn a_raising_script_exits_1_with_the_traceback_on_stderr() {
        let dir = tempfile::tempdir().unwrap();
        let o = run(
            dir.path(),
            "import amalgam\n\
             print('before', flush=True)\n\
             def inner():\n    \
                 amalgam.new('x').params.add('w', '10 mm +')\n\
             inner()\n",
            &[],
        );
        let err = text(&o.stderr);
        eprintln!("{err}");
        assert_eq!(o.status.code(), Some(1), "{err}");
        assert_eq!(text(&o.stdout).trim_end(), "before");
        assert!(
            err.starts_with("Traceback (most recent call last):"),
            "{err}"
        );
        assert!(err.contains("line 5, in <module>"), "{err}");
        assert!(err.contains("line 4, in inner"), "{err}");
        assert!(err.contains("amalgam.CommandError"), "{err}");
        // The runner's own frames are not part of the script's traceback.
        assert!(!err.contains("runpy"), "{err}");
    }

    #[test]
    fn sys_exit_gives_its_code() {
        let dir = tempfile::tempdir().unwrap();
        for (source, code, stderr) in [
            ("import sys; sys.exit()", 0, ""),
            ("import sys; sys.exit(0)", 0, ""),
            ("import sys; sys.exit(3)", 3, ""),
            ("import sys; sys.exit('bad input')", 1, "bad input"),
            ("raise SystemExit(7)", 7, ""),
        ] {
            let o = run(dir.path(), source, &[]);
            assert_eq!(o.status.code(), Some(code), "{source}: {}", text(&o.stderr));
            assert_eq!(text(&o.stderr).trim_end(), stderr, "{source}");
        }
    }

    #[test]
    fn a_syntax_error_exits_1() {
        let dir = tempfile::tempdir().unwrap();
        let o = run(dir.path(), "print('a'\n", &[]);
        assert_eq!(o.status.code(), Some(1));
        assert!(
            text(&o.stderr).contains("SyntaxError"),
            "{}",
            text(&o.stderr)
        );
    }

    // ---- Ctrl+C -----------------------------------------------------------------------------

    const BUDGET: Duration = Duration::from_millis(500);

    /// The child's standard output lines, as they come.
    fn stdout_lines(child: &mut Child) -> mpsc::Receiver<String> {
        let out = child.stdout.take().unwrap();
        let (tx, rx) = mpsc::channel();
        thread::spawn(move || {
            for line in BufReader::new(out).lines().map_while(Result::ok) {
                if tx.send(line).is_err() {
                    break;
                }
            }
        });
        rx
    }

    /// Runs `source` in its own process group, waits for its `ready` line, sends Ctrl+Break
    /// `delay` later and returns the exit code, the time to exit and stderr.
    fn interrupted(source: &str, delay: Duration) -> (Option<i32>, Duration, String) {
        let dir = tempfile::tempdir().unwrap();
        let s = script(dir.path(), "script.py", source);
        let mut c = run_command(&s, &[], dir.path());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            const CREATE_NEW_PROCESS_GROUP: u32 = 0x0000_0200;
            console::ensure();
            c.creation_flags(CREATE_NEW_PROCESS_GROUP);
        }
        let mut child = c.spawn().unwrap();
        let lines = stdout_lines(&mut child);
        let ready = lines.recv_timeout(Duration::from_secs(120));
        assert_eq!(ready.as_deref(), Ok("ready"), "no ready line");
        thread::sleep(delay);
        let sent = Instant::now();
        #[cfg(windows)]
        console::interrupt(child.id());
        #[cfg(not(windows))]
        assert!(
            std::process::Command::new("kill")
                .args(["-INT", &child.id().to_string()])
                .status()
                .unwrap()
                .success()
        );
        let status = loop {
            if let Some(status) = child.try_wait().unwrap() {
                break status;
            }
            if sent.elapsed() > Duration::from_secs(20) {
                child.kill().unwrap();
                panic!("the interrupted script did not end");
            }
            thread::sleep(Duration::from_millis(1));
        };
        let latency = sent.elapsed();
        let mut err = String::new();
        std::io::Read::read_to_string(&mut child.stderr.take().unwrap(), &mut err).unwrap();
        (status.code(), latency, err)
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

    #[test]
    fn ctrl_c_in_python_code_exits_130() {
        let (code, latency, err) = interrupted(
            "import time\n\
             print('ready', flush=True)\n\
             while True:\n    \
                 time.sleep(0.01)\n",
            Duration::from_millis(50),
        );
        eprintln!("[interrupt] python loop: exit {code:?} after {latency:?}");
        assert_eq!(code, Some(130), "{err}");
        assert!(err.contains("KeyboardInterrupt"), "{err}");
        assert!(latency < BUDGET, "{latency:?}");
    }

    #[test]
    fn ctrl_c_during_a_recompute_cancels_it_and_exits_130() {
        // `test.slow` (amg-doc test features, linked into the test build of amg-cli) sleeps in
        // 1 ms cancellable slices; the recompute waits with the GIL released and polls Ctrl+C.
        let (code, latency, err) = interrupted(
            "import amalgam\n\
             doc = amalgam.new('slow')\n\
             doc.features.add_raw('test.slow', {'ms': {'Inline': '60000'}, 'tag': 1, 'panic': False})\n\
             print('ready', flush=True)\n\
             doc.recompute()\n\
             print('not interrupted')\n",
            Duration::from_millis(200),
        );
        eprintln!("[interrupt] recompute: exit {code:?} after {latency:?}");
        assert_eq!(code, Some(130), "{err}");
        assert!(err.contains("KeyboardInterrupt"), "{err}");
        assert!(latency < BUDGET, "{latency:?}");
    }

    #[test]
    fn a_script_that_catches_keyboard_interrupt_decides_its_exit_code() {
        let (code, _, err) = interrupted(
            "import sys, time\n\
             print('ready', flush=True)\n\
             try:\n    \
                 while True:\n        \
                     time.sleep(0.01)\n\
             except KeyboardInterrupt:\n    \
                 print('cleaned up', file=sys.stderr)\n    \
                 sys.exit(5)\n",
            Duration::from_millis(50),
        );
        assert_eq!(code, Some(5), "{err}");
        assert_eq!(err.trim_end(), "cleaned up");
    }
}
