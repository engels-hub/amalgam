//! Native crash capture (S00 §4, FND-12): out-of-process minidumps of crashes that are not Rust
//! panics, such as an access violation inside a C++ dependency.
//!
//! # Two processes
//! [`install_native_crash_capture`] starts the running executable again with
//! [`CRASH_SERVER_ARG`]; that process only waits for a request and writes the minidump
//! (`minidumper`), because a crashed process cannot be trusted to dump itself. The binary must
//! therefore call [`run_crash_server_if_requested`] first thing in `main`. The server ends when
//! the connection closes or its stdin reaches end of file, so it never outlives its parent.
//!
//! # On a crash
//! `crash-handler` catches unhandled structured exceptions, C `abort()`, invalid-parameter and
//! pure-call failures. The crashing thread only asks the server for the dump (no allocation
//! needed) and then waits. A thread created at install time does the rest:
//! 1. writes `crash-<utc>.txt` beside `crash-<utc>.dmp` (header and last log lines),
//! 2. runs the recovery hooks, with the same isolation and time limit as the panic hook, and
//!    appends their results and the crash-info sections to the report,
//! 3. prints `Crash dump:`, `Recovery file:` and `Crash report:` to stderr and logs them.
//!
//! The process then ends as it would have (the exit status of an access violation stays
//! `0xC0000005`). Rust panics do not come this way; the panic hook handles them as before.
//!
//! Not caught: `__fastfail` (so `std::process::abort`), a process killed from outside, and a
//! stack overflow on a foreign thread that reserved no stack for exception handling.

use std::{io, time::Duration};

/// First command-line argument of the crash-server process. Internal: not a user option.
pub const CRASH_SERVER_ARG: &str = "--amg-crash-server";
/// How long a crashing process waits for its minidump before it gives up on the server and goes
/// on to the recovery hooks.
pub const DUMP_TIMEOUT: Duration = Duration::from_secs(30);

/// Failure of [`install_native_crash_capture`]. The program can go on without the capture.
#[derive(Debug, thiserror::Error)]
pub enum NativeCrashError {
    /// Native crash capture exists on Windows only.
    #[error("native crash capture is not supported on this platform")]
    Unsupported,
    /// A capture is already installed, or this process is itself a crash server.
    #[error("native crash capture is already installed")]
    AlreadyInstalled,
    /// The crash-server process (or a helper thread) could not be started.
    #[error("cannot start the crash server: {0}")]
    Spawn(#[source] io::Error),
    /// The crash server started but did not become ready.
    #[error("the crash server did not start: {0}")]
    Server(String),
    /// Connecting to the crash server or installing the exception handler failed.
    #[error("cannot attach the crash handler: {0}")]
    Attach(String),
}

impl amg_core::Diagnostic for NativeCrashError {
    fn hint(&self) -> Option<String> {
        match self {
            NativeCrashError::Server(_) => Some(
                "the binary must call `diag::run_crash_server_if_requested` first in `main`"
                    .to_owned(),
            ),
            _ => None,
        }
    }
}

#[cfg(windows)]
pub use imp::{NativeCrashGuard, install_native_crash_capture, run_crash_server_if_requested};

#[cfg(not(windows))]
pub use unsupported::{
    NativeCrashGuard, install_native_crash_capture, run_crash_server_if_requested,
};

#[cfg(not(windows))]
mod unsupported {
    use super::NativeCrashError;

    /// Never constructed on this platform.
    #[derive(Debug)]
    pub struct NativeCrashGuard(std::convert::Infallible);

    /// Always [`NativeCrashError::Unsupported`] on this platform.
    pub fn install_native_crash_capture() -> Result<NativeCrashGuard, NativeCrashError> {
        Err(NativeCrashError::Unsupported)
    }

    /// Always `None` on this platform.
    pub fn run_crash_server_if_requested() -> Option<std::process::ExitCode> {
        None
    }
}

#[cfg(windows)]
mod imp {
    use std::{
        ffi::OsString,
        fmt::{self, Write as _},
        fs::File,
        io::{self, BufRead as _, Read as _, Write as _},
        os::windows::process::CommandExt as _,
        path::{Path, PathBuf},
        process::{Child, Command, ExitCode, Stdio},
        sync::{
            Arc,
            atomic::{AtomicBool, Ordering},
        },
        time::{Duration, Instant, SystemTime, UNIX_EPOCH},
    };

    use crash_handler::{CrashContext, CrashEventResult, CrashHandler};
    use crossbeam_channel::{Receiver, Sender};
    use minidumper::{Client, LoopAction, MinidumpBinary, Server, ServerHandler, SocketName};
    use parking_lot::Mutex;

    use super::{
        super::{DiagConfig, hook, installed, ring, time::Utc},
        CRASH_SERVER_ARG, DUMP_TIMEOUT, NativeCrashError,
    };

    /// Set in the server's environment, so that a binary which forgets
    /// [`run_crash_server_if_requested`] cannot start servers without end.
    const SERVER_ENV: &str = "AMG_CRASH_SERVER";
    /// Win32 `DETACHED_PROCESS`: the server has no console, so Ctrl+C / Ctrl+Break aimed at the
    /// application do not end it, and no window appears.
    const DETACHED_PROCESS: u32 = 0x0000_0008;
    /// How long [`install_native_crash_capture`] waits for the server to be ready.
    const START_TIMEOUT: Duration = Duration::from_secs(10);
    /// How long to wait for the server's answer line after it acknowledged a dump request.
    const REPLY_TIMEOUT: Duration = Duration::from_secs(5);
    /// Upper limit on the crashing thread's wait for the crash thread (each hook has its own
    /// [`hook::HOOK_TIMEOUT`]).
    const CRASH_TIMEOUT: Duration = Duration::from_secs(90);
    /// Pseudo exception codes `crash-handler` makes up for CRT failures that are not exceptions.
    const INVALID_PARAMETER: u32 = 0xC000_000D;
    const PURECALL: u32 = 0xC000_0025;

    /// Server → parent lines on the server's stdout.
    const READY: &str = "ready";
    const DUMP: &str = "dump ";
    const ERROR: &str = "error ";

    /// One capture per process.
    static ACTIVE: AtomicBool = AtomicBool::new(false);

    /// What the crashing thread tells the crash thread.
    #[derive(Clone, Copy, Debug)]
    enum Event {
        /// The dump is about to be requested.
        Dumping { code: u32, thread_id: u32 },
        /// The request returned; `acknowledged` if the server answered it.
        Dumped { acknowledged: bool },
    }

    /// Keeps native crash capture installed. Hold it for the whole process; dropping it removes
    /// the exception handler and ends the crash server.
    #[must_use = "dropping the guard ends native crash capture"]
    pub struct NativeCrashGuard {
        handler: Option<CrashHandler>,
        server: Arc<Mutex<Child>>,
        dir: PathBuf,
    }

    impl fmt::Debug for NativeCrashGuard {
        fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
            f.debug_struct("NativeCrashGuard")
                .field("dir", &self.dir)
                .field("server_pid", &self.server.lock().id())
                .finish_non_exhaustive()
        }
    }

    impl Drop for NativeCrashGuard {
        fn drop(&mut self) {
            // Detaching drops the client connection (the server then exits) and the event
            // sender (the crash thread then exits).
            drop(self.handler.take());
            drop(self.server.lock().stdin.take());
            ACTIVE.store(false, Ordering::Release);
        }
    }

    /// Starts the crash-server process and installs the native exception handler (see the
    /// [module docs](super)). Dumps and reports go to the log directory of [`super::super::init`]
    /// (call it first), else to the default one.
    ///
    /// Requires [`run_crash_server_if_requested`] at the start of this executable's `main`.
    pub fn install_native_crash_capture() -> Result<NativeCrashGuard, NativeCrashError> {
        if std::env::var_os(SERVER_ENV).is_some() || ACTIVE.swap(true, Ordering::AcqRel) {
            return Err(NativeCrashError::AlreadyInstalled);
        }
        install().inspect_err(|_| ACTIVE.store(false, Ordering::Release))
    }

    fn install() -> Result<NativeCrashGuard, NativeCrashError> {
        let start = Instant::now();
        let dir = installed().map_or_else(
            || DiagConfig::default().resolved_log_dir(),
            |i| i.log_dir.clone(),
        );
        // The server runs in another working directory.
        let dir = std::path::absolute(&dir).map_err(NativeCrashError::Spawn)?;
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos());
        // Short, because a Windows socket path is limited to 107 bytes.
        let socket = std::env::temp_dir().join(format!(
            "amg-{:x}-{:x}.sock",
            std::process::id(),
            nanos & 0xFFFF_FFFF
        ));

        let exe = std::env::current_exe().map_err(NativeCrashError::Spawn)?;
        let mut child = Command::new(exe)
            .arg(CRASH_SERVER_ARG)
            .arg(&socket)
            .arg(&dir)
            .env(SERVER_ENV, "1")
            // Do not keep the caller's working directory in use.
            .current_dir(std::env::temp_dir())
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .creation_flags(DETACHED_PROCESS)
            .spawn()
            .map_err(NativeCrashError::Spawn)?;
        let stdout = child.stdout.take();
        let server = Arc::new(Mutex::new(child));
        let failed = |e: NativeCrashError| {
            let mut child = server.lock();
            let _ = child.kill();
            let _ = child.wait();
            e
        };

        // A thread reads the server's lines, so every wait for one has a time limit.
        let (line_tx, lines) = crossbeam_channel::unbounded::<String>();
        std::thread::Builder::new()
            .name("amg-crash-pipe".to_owned())
            .spawn(move || {
                let Some(stdout) = stdout else { return };
                for line in io::BufReader::new(stdout).lines() {
                    let Ok(line) = line else { break };
                    if line_tx.send(line).is_err() {
                        break;
                    }
                }
            })
            .map_err(|e| failed(NativeCrashError::Spawn(e)))?;
        match lines.recv_timeout(START_TIMEOUT) {
            Ok(line) if line == READY => {}
            Ok(line) => return Err(failed(NativeCrashError::Server(line))),
            Err(e) => return Err(failed(NativeCrashError::Server(e.to_string()))),
        }
        let client = Client::with_name(SocketName::Path(&socket))
            .map_err(|e| failed(NativeCrashError::Attach(e.to_string())))?;

        let (events, event_rx) = crossbeam_channel::bounded::<Event>(2);
        let done = Arc::new(AtomicBool::new(false));
        let crash = CrashThread {
            events: event_rx,
            lines,
            server: Arc::clone(&server),
            done: Arc::clone(&done),
        };
        std::thread::Builder::new()
            .name("amg-native-crash".to_owned())
            .spawn(move || crash.run())
            .map_err(|e| failed(NativeCrashError::Spawn(e)))?;

        let handler = attach(client, events, done)
            .map_err(|e| failed(NativeCrashError::Attach(e.to_string())))?;
        tracing::info!(
            dir = %dir.display(),
            server_pid = server.lock().id(),
            elapsed_ms = (start.elapsed().as_secs_f64() * 1e3).round(),
            "native crash capture installed"
        );
        Ok(NativeCrashGuard {
            handler: Some(handler),
            server,
            dir,
        })
    }

    #[allow(unsafe_code)] // Documented FFI boundary: the OS exception filter.
    fn attach(
        client: Client,
        events: Sender<Event>,
        done: Arc<AtomicBool>,
    ) -> Result<CrashHandler, crash_handler::Error> {
        let handled = AtomicBool::new(false);
        let on_crash = move |context: &CrashContext| {
            let code = context.exception_code as u32;
            // Invalid-parameter and pure-call failures must end the way the CRT ends them:
            // "handled" would resume the caller, or exit with status 0.
            let result = CrashEventResult::Handled(!matches!(code, INVALID_PARAMETER | PURECALL));
            if handled.swap(true, Ordering::AcqRel) {
                return result;
            }
            let _ = events.try_send(Event::Dumping {
                code,
                thread_id: context.thread_id,
            });
            let acknowledged = client.request_dump(context).is_ok();
            let _ = events.try_send(Event::Dumped { acknowledged });
            // Sleeping needs no heap and no lock, either of which this thread may hold.
            let start = Instant::now();
            while !done.load(Ordering::Acquire) && start.elapsed() < CRASH_TIMEOUT {
                std::thread::sleep(Duration::from_millis(10));
            }
            result
        };
        // SAFETY: `on_crash` runs in a compromised context, on the faulting thread. It keeps to
        // atomics, a send into a preallocated channel, `Client::request_dump` (a fixed stack
        // buffer written to an open socket, then a blocking read) and sleeping. Everything that
        // allocates, formats or locks runs on the crash thread, and the wait for it is bounded.
        CrashHandler::attach(unsafe { crash_handler::make_crash_event(on_crash) })
    }

    /// The thread that reports a crash while the crashing thread waits.
    struct CrashThread {
        events: Receiver<Event>,
        lines: Receiver<String>,
        server: Arc<Mutex<Child>>,
        done: Arc<AtomicBool>,
    }

    impl CrashThread {
        fn run(self) {
            // Disconnected: the guard was dropped without a crash.
            let Ok(Event::Dumping { code, thread_id }) = self.events.recv() else {
                return;
            };
            let dump = self.wait_for_dump();
            report(code, thread_id, &dump);
            self.done.store(true, Ordering::Release);
        }

        /// The dump's path, or why there is none.
        fn wait_for_dump(&self) -> Result<PathBuf, String> {
            match self.events.recv_timeout(DUMP_TIMEOUT) {
                Ok(Event::Dumped { acknowledged: true }) => {}
                Ok(_) => return Err("the crash server did not answer".to_owned()),
                Err(_) => {
                    // Ending the server releases the crashing thread from its read.
                    if let Some(mut child) = self.server.try_lock_for(Duration::from_secs(1)) {
                        let _ = child.kill();
                    }
                    return Err("timed out".to_owned());
                }
            }
            let line = self
                .lines
                .recv_timeout(REPLY_TIMEOUT)
                .map_err(|e| format!("no reply from the crash server: {e}"))?;
            match line.strip_prefix(DUMP) {
                Some(path) => Ok(PathBuf::from(path)),
                None => Err(line.strip_prefix(ERROR).unwrap_or(&line).to_owned()),
            }
        }
    }

    /// Writes the text report, runs the recovery hooks and announces the results. Files come
    /// first and stderr last: the crashing thread may hold the stderr lock.
    fn report(code: u32, thread_id: u32, dump: &Result<PathBuf, String>) {
        // Snapshot before anything below logs.
        let last_lines = ring::snapshot();
        let installed = installed();
        let app = installed.map_or("amalgam", |i| i.app_name);
        let dir = installed.map_or_else(
            || DiagConfig::default().resolved_log_dir(),
            |i| i.log_dir.clone(),
        );
        let message = format!("native crash: exception 0x{code:08X} ({})", name_of(code));
        let dump_text = match dump {
            Ok(path) => path.display().to_string(),
            Err(why) => format!("not written ({why})"),
        };
        let now = Utc::now();

        let mut head = String::new();
        let _ = writeln!(head, "Amalgam crash report");
        let _ = writeln!(head, "app:        {app}");
        let _ = writeln!(
            head,
            "version:    {}",
            installed.map_or(env!("CARGO_PKG_VERSION"), |i| i.version)
        );
        let _ = writeln!(
            head,
            "git sha:    {}",
            installed.map_or("unknown", |i| i.git_sha)
        );
        let _ = writeln!(head, "time (UTC): {}", now.rfc3339());
        let _ = writeln!(
            head,
            "os:         {} {}",
            std::env::consts::OS,
            std::env::consts::ARCH
        );
        let _ = writeln!(head, "thread:     id {thread_id}");
        let _ = writeln!(head, "message:    {message}");
        let _ = writeln!(head, "minidump:   {dump_text}");
        hook::write_log_section(&mut head, last_lines.as_deref());
        // Written before the hooks run: one of them may take the process down.
        let written = create_report(&dir, &now, dump.as_deref().ok())
            .and_then(|(mut file, path)| write_synced(&mut file, &head).map(|()| (file, path)));

        let recovery = hook::run_recovery_hooks();
        let mut tail = String::new();
        hook::write_info_section(&mut tail, &hook::collect_crash_info());
        hook::write_recovery_section(&mut tail, &recovery);
        let written =
            written.and_then(|(mut file, path)| write_synced(&mut file, &tail).map(|()| path));

        let mut notes = vec![format!("{app} crashed: {message}")];
        notes.push(format!("Crash dump: {dump_text}"));
        notes.extend(
            hook::saved_paths(&recovery).map(|p| format!("Recovery file: {}", p.display())),
        );
        notes.push(match written {
            Ok(path) => format!("Crash report: {}", path.display()),
            Err(e) => format!("could not write a crash report to {}: {e}", dir.display()),
        });
        for note in &notes {
            // Not `eprintln!`, which panics if stderr is gone.
            let _ = writeln!(io::stderr(), "{note}");
        }
        for note in &notes {
            tracing::error!(target: "amg::crash", "{note}");
        }
        // The process ends without dropping the log guard: let the writer thread catch up.
        std::thread::sleep(Duration::from_millis(200));
    }

    /// `crash-<utc>.txt` named after the dump, else under its own new name.
    fn create_report(dir: &Path, now: &Utc, dump: Option<&Path>) -> io::Result<(File, PathBuf)> {
        if let Some(path) = dump.map(|d| d.with_extension("txt"))
            && let Ok(file) = File::options().write(true).create_new(true).open(&path)
        {
            return Ok((file, path));
        }
        hook::create_crash_file(dir, now, "txt")
    }

    fn write_synced(file: &mut File, text: &str) -> io::Result<()> {
        file.write_all(text.as_bytes())?;
        file.sync_all()
    }

    fn name_of(code: u32) -> &'static str {
        match code {
            0x4000_0015 => "abort",
            0x8000_0003 => "breakpoint",
            0xC000_0005 => "access violation",
            0xC000_001D => "illegal instruction",
            0xC000_0094 => "integer division by zero",
            0xC000_00FD => "stack overflow",
            0xC000_0374 => "heap corruption",
            0xE06D_7363 => "unhandled C++ exception",
            INVALID_PARAMETER => "invalid parameter",
            PURECALL => "pure virtual call",
            _ => "unknown",
        }
    }

    /// If this process was started as the crash server ([`CRASH_SERVER_ARG`]), runs the server
    /// until its parent goes away and returns the exit code for `main`; otherwise returns `None`
    /// at once. Call it before anything else in `main`, in particular before argument parsing.
    pub fn run_crash_server_if_requested() -> Option<ExitCode> {
        let mut args = std::env::args_os().skip(1);
        if args.next()? != CRASH_SERVER_ARG {
            return None;
        }
        Some(match serve(args.next(), args.next()) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                reply(&format!("{ERROR}{e}"));
                ExitCode::FAILURE
            }
        })
    }

    fn serve(socket: Option<OsString>, dir: Option<OsString>) -> Result<(), String> {
        let (Some(socket), Some(dir)) = (socket, dir) else {
            return Err(format!("usage: {CRASH_SERVER_ARG} <socket> <dump-dir>"));
        };
        let socket = PathBuf::from(socket);
        let mut server = Server::with_name(SocketName::Path(&socket)).map_err(|e| e.to_string())?;
        // End of file on stdin: the parent is gone, however it ended.
        let shutdown = Arc::new(AtomicBool::new(false));
        let stop = Arc::clone(&shutdown);
        std::thread::Builder::new()
            .name("amg-crash-parent".to_owned())
            .spawn(move || {
                let mut sink = [0u8; 64];
                while matches!(io::stdin().read(&mut sink), Ok(n) if n > 0) {}
                stop.store(true, Ordering::Relaxed);
            })
            .map_err(|e| e.to_string())?;
        reply(READY);
        let writer = DumpWriter { dir: dir.into() };
        server
            .run(Box::new(writer), &shutdown, None)
            .map_err(|e| e.to_string())
    }

    /// Sends one line to the parent. A parent that is gone needs no answer.
    fn reply(line: &str) {
        let mut out = io::stdout().lock();
        let _ = writeln!(out, "{line}").and_then(|()| out.flush());
    }

    /// The server side of one dump request.
    struct DumpWriter {
        dir: PathBuf,
    }

    impl ServerHandler for DumpWriter {
        fn create_minidump_file(&self) -> Result<(File, PathBuf), io::Error> {
            // `minidumper` does not call `on_minidump_created` if this fails: answer here.
            hook::create_crash_file(&self.dir, &Utc::now(), "dmp")
                .inspect_err(|e| reply(&format!("{ERROR}cannot create the dump file: {e}")))
        }

        fn on_minidump_created(
            &self,
            result: Result<MinidumpBinary, minidumper::Error>,
        ) -> LoopAction {
            match result {
                Ok(dump) => match dump.file.sync_all() {
                    Ok(()) => reply(&format!("{DUMP}{}", dump.path.display())),
                    Err(e) => reply(&format!("{ERROR}{e}")),
                },
                Err(e) => {
                    // The file stays: a partial dump can still be read.
                    reply(&format!("{ERROR}{e}"));
                }
            }
            LoopAction::Continue
        }

        fn on_message(&self, _kind: u32, _buffer: Vec<u8>) {}

        fn on_client_disconnected(&self, num_clients: usize) -> LoopAction {
            // Also the case after a dump: `minidumper` drops the connection that asked for it.
            if num_clients == 0 {
                LoopAction::Exit
            } else {
                LoopAction::Continue
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn exception_codes_have_names() {
            assert_eq!(name_of(0xC000_0005), "access violation");
            assert_eq!(name_of(0x1234), "unknown");
        }

        #[test]
        fn report_is_named_after_the_dump() {
            let dir = std::env::temp_dir().join(format!("amg-native-unit-{}", std::process::id()));
            let now = Utc::now();
            let (_dump, dump_path) = hook::create_crash_file(&dir, &now, "dmp").unwrap();
            let (_a, a) = create_report(&dir, &now, Some(&dump_path)).unwrap();
            assert_eq!(a, dump_path.with_extension("txt"));
            // Taken: a new name, never an overwrite.
            let (_b, b) = create_report(&dir, &now, Some(&dump_path)).unwrap();
            assert_ne!(a, b);
            let _ = std::fs::remove_dir_all(&dir);
        }

        #[test]
        fn dump_writer_answers_when_the_directory_is_unusable() {
            let file = std::env::temp_dir().join(format!("amg-native-file-{}", std::process::id()));
            std::fs::write(&file, b"not a directory").unwrap();
            let writer = DumpWriter { dir: file.clone() };
            assert!(writer.create_minidump_file().is_err());
            assert!(writer.on_client_disconnected(0) == LoopAction::Exit);
            let _ = std::fs::remove_file(&file);
        }
    }
}
