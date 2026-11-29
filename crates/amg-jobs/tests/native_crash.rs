//! FND-12 process-level test: a child process (this binary, re-run with an env switch) installs
//! diagnostics and native crash capture, then crashes in native code. The parent checks the
//! minidump, the text report and the recovery hook, then parses the dump (`minidump`) and unwinds
//! and symbolises the crashed thread with `dbghelp`, the library WinDbg uses for that.
//!
//! No libtest harness: the same binary must also run as the crash server, which needs its own
//! `main`. The `--list` / `<name> --exact` protocol below is what `cargo nextest` needs.

#![allow(clippy::unwrap_used, clippy::expect_used, reason = "test code")]
#![allow(clippy::print_stdout, clippy::print_stderr, reason = "test harness")]

use std::process::ExitCode;

fn main() -> ExitCode {
    #[cfg(windows)]
    {
        windows::main()
    }
    #[cfg(not(windows))]
    {
        ExitCode::SUCCESS
    }
}

// FFI: the C runtime calls that crash the child, and `dbghelp` in the parent.
#[allow(unsafe_code)]
#[cfg(windows)]
mod windows {
    use std::{
        ffi::c_char,
        hint::black_box,
        path::{Path, PathBuf},
        process::{Command, ExitCode, Output},
        time::{Duration, Instant, SystemTime, UNIX_EPOCH},
    };

    use amg_jobs::{
        Cancelled, JobSystem, JobSystemConfig, SpawnOptions,
        diag::{self, DiagConfig, LOG_DIR_ENV, LOG_ENV, NativeCrashError},
    };

    const CHILD_ENV: &str = "AMG_NATIVE_CRASH_CHILD";
    const VERSION: &str = "9.8.7-nativetest";
    const SHA: &str = "feedc0ffee12";
    const ACCESS_VIOLATION: u32 = 0xC000_0005;
    const STACK_OVERFLOW: u32 = 0xC000_00FD;
    const ABORT: u32 = 0x4000_0015;

    unsafe extern "C" {
        /// The C runtime's `strlen` (ucrtbase / vcruntime): native code that faults on null.
        fn strlen(s: *const c_char) -> usize;
        /// The C runtime's `abort`: raises `SIGABRT`, then ends the process.
        fn abort() -> !;
    }

    const TESTS: &[(&str, fn())] = &[
        (
            "null_dereference_through_ffi_writes_a_dump_and_runs_recovery",
            null_dereference,
        ),
        ("c_abort_writes_a_dump", c_abort),
        ("stack_overflow_writes_a_dump", stack_overflow),
        ("recovery_runs_when_the_crash_server_is_gone", server_gone),
        ("panic_path_is_unchanged_with_capture_installed", panic_path),
        ("clean_exit_leaves_nothing_behind", clean_exit),
    ];

    pub(super) fn main() -> ExitCode {
        if let Some(code) = diag::run_crash_server_if_requested() {
            return code;
        }
        if let Ok(mode) = std::env::var(CHILD_ENV) {
            child(&mode);
            return ExitCode::SUCCESS;
        }
        let args: Vec<String> = std::env::args().skip(1).collect();
        let flag = |f: &str| args.iter().any(|a| a == f);
        if flag("--list") {
            // No ignored tests.
            if !flag("--ignored") {
                for (name, _) in TESTS {
                    println!("{name}: test");
                }
            }
            return ExitCode::SUCCESS;
        }
        let filter = args.iter().find(|a| !a.starts_with('-'));
        for (name, test) in TESTS {
            let selected = filter.is_none_or(|f| {
                if flag("--exact") {
                    f == name
                } else {
                    name.contains(f.as_str())
                }
            });
            if selected {
                test();
                println!("test {name} ... ok");
            }
        }
        ExitCode::SUCCESS
    }

    // ---- the child --------------------------------------------------------------------------

    fn child(mode: &str) {
        let dir = PathBuf::from(std::env::var_os(LOG_DIR_ENV).unwrap());
        let guard = diag::init(&DiagConfig {
            app_name: "native-test",
            version: VERSION,
            git_sha: SHA,
            log_dir: None,
            default_filter: "info",
            stderr: false,
        })
        .unwrap();
        let recovery = dir.join("recovery.amg");
        diag::register_recovery_hook(
            "test-autosave",
            Box::new(move || {
                std::fs::write(&recovery, b"recovered").ok()?;
                Some(recovery.clone())
            }),
        );
        diag::register_crash_info("adapter", Box::new(|| "Test Adapter (WARP)".to_owned()));
        let capture = diag::install_native_crash_capture().unwrap();
        assert!(matches!(
            diag::install_native_crash_capture(),
            Err(NativeCrashError::AlreadyInstalled)
        ));
        tracing::info!("context line before crash");
        match mode {
            // On a job thread, as a crash inside OCCT or Manifold would be.
            "null" => {
                let jobs = JobSystem::new(JobSystemConfig::default()).unwrap();
                let handle = jobs.spawn_fn("crash", SpawnOptions::default(), |_ctx| {
                    Ok::<_, Cancelled>(amg_fnd12_rust_caller())
                });
                let result = handle.wait_blocking();
                println!("the process survived: {result:?}");
            }
            // SAFETY: `abort` has no preconditions; ending the process is the point.
            "abort" => unsafe { abort() },
            "overflow" => println!("{}", recurse(0)),
            "orphan" => {
                // The guard's `Debug` output names the server this child started.
                let debug = format!("{capture:?}");
                let pid: String = debug
                    .split("server_pid: ")
                    .nth(1)
                    .unwrap()
                    .chars()
                    .take_while(char::is_ascii_digit)
                    .collect();
                let killed = Command::new("taskkill")
                    .args(["/F", "/PID", &pid])
                    .output()
                    .unwrap();
                assert!(killed.status.success(), "{killed:?}");
                amg_fnd12_rust_caller();
            }
            "panic" => {
                let _guard = guard;
                panic!("deliberate panic with native capture installed");
            }
            "clean" => {
                drop(capture);
                // A dropped capture can be installed again.
                drop(diag::install_native_crash_capture().unwrap());
            }
            other => panic!("unknown child mode {other}"),
        }
    }

    #[inline(never)]
    fn amg_fnd12_rust_caller() -> usize {
        black_box(amg_fnd12_crash_through_ffi(black_box(std::ptr::null()))) + 1
    }

    #[inline(never)]
    fn amg_fnd12_crash_through_ffi(s: *const c_char) -> usize {
        // SAFETY: none. `s` is null, so `strlen` reads address 0: the access violation under
        // test, in a process that exists to crash.
        black_box(unsafe { strlen(s) }) + 1
    }

    #[inline(never)]
    #[allow(unconditional_recursion)]
    fn recurse(depth: u64) -> u64 {
        let frame = black_box([depth; 128]);
        recurse(depth + 1) + black_box(frame)[0]
    }

    // ---- the parent -------------------------------------------------------------------------

    struct Run {
        dir: PathBuf,
        out: Output,
        context: String,
    }

    impl Drop for Run {
        fn drop(&mut self) {
            if !std::thread::panicking() {
                let _ = std::fs::remove_dir_all(&self.dir);
            }
        }
    }

    fn run_child(mode: &str) -> Run {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        // Short names: the socket path below is limited to 107 bytes.
        let dir = std::env::temp_dir().join(format!(
            "amg-nc-{mode}-{:x}",
            nanos ^ u128::from(std::process::id())
        ));
        // The child's temp directory holds the crash server's socket.
        let tmp = dir.join("t");
        std::fs::create_dir_all(&tmp).unwrap();
        let out = Command::new(std::env::current_exe().unwrap())
            .env(CHILD_ENV, mode)
            .env(LOG_DIR_ENV, &dir)
            .env("TMP", &tmp)
            .env("TEMP", &tmp)
            .env_remove(LOG_ENV)
            .output()
            .unwrap();
        let context = format!(
            "log dir {}\nstatus {:?}\n--- stdout\n{}\n--- stderr\n{}",
            dir.display(),
            out.status,
            String::from_utf8_lossy(&out.stdout),
            String::from_utf8_lossy(&out.stderr)
        );
        Run { dir, out, context }
    }

    fn files(dir: &Path, suffix: &str) -> Vec<PathBuf> {
        let mut v: Vec<PathBuf> = std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter(|p| p.file_name().unwrap().to_string_lossy().ends_with(suffix))
            .collect();
        v.sort();
        v
    }

    /// The server removes its socket when it ends, which it does shortly after its parent.
    fn assert_server_ended(run: &Run) {
        let tmp = run.dir.join("t");
        let start = Instant::now();
        while !files(&tmp, ".sock").is_empty() {
            assert!(
                start.elapsed() < Duration::from_secs(10),
                "crash server still running\n{}",
                run.context
            );
            std::thread::sleep(Duration::from_millis(20));
        }
    }

    /// Checks what every captured crash leaves behind and returns the dump and the report.
    fn check_captured(run: &Run, code: u32) -> (PathBuf, String) {
        let ctx = &run.context;
        let stderr = String::from_utf8_lossy(&run.out.stderr);
        let line = |prefix: &str| -> PathBuf {
            stderr
                .lines()
                .find_map(|l| l.trim().strip_prefix(prefix))
                .unwrap_or_else(|| panic!("no `{prefix}` line\n{ctx}"))
                .into()
        };
        let dumps = files(&run.dir, ".dmp");
        let reports = files(&run.dir, ".txt");
        assert_eq!(dumps.len(), 1, "{dumps:?}\n{ctx}");
        assert_eq!(reports.len(), 1, "{reports:?}\n{ctx}");
        assert_eq!(reports[0], dumps[0].with_extension("txt"));
        assert!(
            dumps[0]
                .file_name()
                .unwrap()
                .to_string_lossy()
                .starts_with("crash-")
        );
        assert_eq!(line("Crash dump: "), dumps[0], "{ctx}");
        assert_eq!(line("Crash report: "), reports[0], "{ctx}");
        // The recovery hook ran.
        let recovery = line("Recovery file: ");
        assert_eq!(recovery, run.dir.join("recovery.amg"));
        assert_eq!(std::fs::read(&recovery).unwrap(), b"recovered");

        let report = std::fs::read_to_string(&reports[0]).unwrap();
        for needle in [
            &format!("version:    {VERSION}") as &str,
            &format!("git sha:    {SHA}"),
            &format!("exception 0x{code:08X}"),
            &format!("minidump:   {}", dumps[0].display()),
            "adapter: Test Adapter (WARP)",
            "test-autosave: saved",
            "context line before crash",
        ] {
            assert!(
                report.contains(needle),
                "report lacks {needle:?}:\n{report}"
            );
        }
        let log: String = files(&run.dir, ".log")
            .iter()
            .map(|p| std::fs::read_to_string(p).unwrap())
            .collect();
        assert!(log.contains("native crash: exception"), "{log}");
        assert_server_ended(run);
        (dumps[0].clone(), report)
    }

    fn null_dereference() {
        let run = run_child("null");
        // The process still ends with the exception's own status.
        assert_eq!(
            run.out.status.code().map(|c| c as u32),
            Some(ACCESS_VIOLATION),
            "{}",
            run.context
        );
        let (dump, report) = check_captured(&run, ACCESS_VIOLATION);
        let parsed = parse(&dump);
        assert_eq!(parsed.code, ACCESS_VIOLATION);
        // A read of address 0.
        assert_eq!(parsed.parameters, [0, 0]);
        assert!(
            report.contains(&format!("thread:     id {}", parsed.thread_id)),
            "{report}"
        );
        let frames = walk::stack(&parsed);
        println!("dump: {} ({} bytes)", dump.display(), parsed.bytes);
        for (i, f) in frames.iter().enumerate() {
            println!("  #{i:02} {f}");
        }
        let top = &frames[0];
        assert!(
            top.contains("strlen") && !top.starts_with("native_crash"),
            "the fault should be in the C runtime: {frames:#?}"
        );
        let find = |name: &str| {
            frames
                .iter()
                .position(|f| f.starts_with("native_crash") && f.contains(name))
                .unwrap_or_else(|| panic!("no Rust frame `{name}` in {frames:#?}"))
        };
        let inner = find("amg_fnd12_crash_through_ffi");
        let outer = find("amg_fnd12_rust_caller");
        assert!(0 < inner && inner < outer, "{frames:#?}");
        // The job system's frames below, with source lines from the PDB.
        assert!(frames.iter().any(|f| f.contains("amg_jobs")), "{frames:#?}");
        assert!(frames[inner].contains("native_crash.rs:"), "{frames:#?}");
    }

    fn c_abort() {
        let run = run_child("abort");
        assert!(!run.out.status.success(), "{}", run.context);
        let (dump, _) = check_captured(&run, ABORT);
        let parsed = parse(&dump);
        assert_eq!(parsed.code, ABORT);
        let frames = walk::stack(&parsed);
        // The C runtime's `abort`, called from the Rust child (inlined into `main`).
        let c = frames
            .iter()
            .position(|f| f == "ucrtbase!abort")
            .unwrap_or_else(|| panic!("no `abort` frame in {frames:#?}"));
        assert!(
            frames[c + 1].starts_with("native_crash") && frames[c + 1].contains("native_crash.rs:"),
            "{frames:#?}"
        );
    }

    fn stack_overflow() {
        let run = run_child("overflow");
        assert_eq!(
            run.out.status.code().map(|c| c as u32),
            Some(STACK_OVERFLOW),
            "{}",
            run.context
        );
        let (dump, _) = check_captured(&run, STACK_OVERFLOW);
        assert_eq!(parse(&dump).code, STACK_OVERFLOW);
    }

    fn server_gone() {
        let run = run_child("orphan");
        let ctx = &run.context;
        assert_eq!(
            run.out.status.code().map(|c| c as u32),
            Some(ACCESS_VIOLATION),
            "{ctx}"
        );
        let stderr = String::from_utf8_lossy(&run.out.stderr);
        assert!(stderr.contains("Crash dump: not written ("), "{ctx}");
        assert!(stderr.contains("Recovery file: "), "{ctx}");
        assert!(files(&run.dir, ".dmp").is_empty(), "{ctx}");
        let reports = files(&run.dir, ".txt");
        assert_eq!(reports.len(), 1, "{ctx}");
        let report = std::fs::read_to_string(&reports[0]).unwrap();
        assert!(report.contains("minidump:   not written ("), "{report}");
        assert!(report.contains("test-autosave: saved"), "{report}");
        assert_eq!(
            std::fs::read(run.dir.join("recovery.amg")).unwrap(),
            b"recovered"
        );
    }

    fn panic_path() {
        let run = run_child("panic");
        let ctx = &run.context;
        assert_eq!(run.out.status.code(), Some(101), "{ctx}");
        assert!(files(&run.dir, ".dmp").is_empty(), "{ctx}");
        let reports = files(&run.dir, ".txt");
        assert_eq!(reports.len(), 1, "{ctx}");
        let report = std::fs::read_to_string(&reports[0]).unwrap();
        for needle in [
            "message:    deliberate panic with native capture installed",
            "test-autosave: saved",
            "[backtrace]",
        ] {
            assert!(report.contains(needle), "{report}");
        }
        assert!(!report.contains("minidump:"), "{report}");
        assert_server_ended(&run);
    }

    fn clean_exit() {
        let run = run_child("clean");
        assert!(run.out.status.success(), "{}", run.context);
        assert!(files(&run.dir, ".dmp").is_empty(), "{}", run.context);
        assert!(files(&run.dir, ".txt").is_empty(), "{}", run.context);
        assert!(run.out.stderr.is_empty(), "{}", run.context);
        assert_server_ended(&run);
    }

    // ---- the dump ---------------------------------------------------------------------------

    struct Module {
        path: String,
        base: u64,
        size: u32,
    }

    /// What the stack walk needs from a dump.
    struct Parsed {
        bytes: usize,
        code: u32,
        parameters: [u64; 2],
        thread_id: u32,
        /// The raw x64 `CONTEXT` at the fault.
        context: Vec<u8>,
        /// `(start address, bytes)` of every memory range in the dump.
        memory: Vec<(u64, Vec<u8>)>,
        modules: Vec<Module>,
    }

    fn parse(path: &Path) -> Parsed {
        use minidump::{
            Minidump, MinidumpException, MinidumpMemoryList, MinidumpModuleList,
            MinidumpSystemInfo, MinidumpThreadList, Module as _,
        };
        let bytes = std::fs::read(path).unwrap();
        let dump = Minidump::read(bytes.as_slice()).expect("a readable minidump");
        dump.get_stream::<MinidumpSystemInfo>().unwrap();
        let exception = dump.get_stream::<MinidumpException<'_>>().unwrap();
        let threads = dump.get_stream::<MinidumpThreadList<'_>>().unwrap();
        let thread_id = exception.get_crashing_thread_id();
        assert!(threads.get_thread(thread_id).is_some());
        let location = exception.raw.thread_context;
        let start = location.rva as usize;
        let context = bytes[start..start + location.data_size as usize].to_vec();
        let record = &exception.raw.exception_record;
        let memory = dump
            .get_stream::<MinidumpMemoryList<'_>>()
            .unwrap()
            .iter()
            .map(|m| (m.base_address, m.bytes.to_vec()))
            .collect();
        let modules = dump
            .get_stream::<MinidumpModuleList>()
            .unwrap()
            .iter()
            .map(|m| Module {
                path: m.code_file().into_owned(),
                base: m.base_address(),
                size: u32::try_from(m.size()).unwrap(),
            })
            .collect();
        Parsed {
            bytes: bytes.len(),
            code: record.exception_code,
            parameters: [
                record.exception_information[0],
                record.exception_information[1],
            ],
            thread_id,
            context,
            memory,
            modules,
        }
    }

    /// Unwinding and symbolising a parsed dump with `dbghelp`.
    mod walk {
        use std::{
            cell::{RefCell, UnsafeCell},
            ptr,
        };

        use windows_sys::Win32::{
            Foundation::HANDLE,
            System::{
                Diagnostics::Debug::{
                    AddrModeFlat, CONTEXT, IMAGEHLP_LINEW64, STACKFRAME64, SYMBOL_INFOW,
                    SYMOPT_LOAD_LINES, SYMOPT_UNDNAME, StackWalk64, SymCleanup, SymFromAddrW,
                    SymGetLineFromAddrW64, SymInitializeW, SymLoadModuleExW, SymSetOptions,
                },
                SystemInformation::IMAGE_FILE_MACHINE_AMD64,
            },
        };

        use super::Parsed;

        /// An arbitrary value that names this symbol session; `dbghelp` never dereferences it
        /// when it is told not to look for modules itself.
        const SESSION: usize = 0x000F_D012;

        /// A readable range of the crashed process: `(start address, bytes)`.
        type Range = (u64, Vec<u8>);

        thread_local! {
            /// What the read callback serves: the dump's memory, then the module images.
            static MEMORY: RefCell<Vec<Range>> = const { RefCell::new(Vec::new()) };
        }

        /// An x64 `.pdata` entry: begin, end and unwind-info RVAs.
        type RuntimeFunction = [u32; 3];

        /// `(base, size, exception directory)` of one module.
        type Table = (u64, u64, Vec<RuntimeFunction>);

        thread_local! {
            static TABLES: RefCell<Vec<Table>> = const { RefCell::new(Vec::new()) };
            /// The entry last returned by [`function_entry`]; `dbghelp` reads it after the call.
            static ENTRY: UnsafeCell<RuntimeFunction> = const { UnsafeCell::new([0; 3]) };
        }

        /// The exception directory (data directory 3) of a PE32+ image laid out as `ranges`.
        fn exception_directory(path: &str, base: u64, ranges: &[Range]) -> Vec<RuntimeFunction> {
            let Ok(file) = std::fs::read(path) else {
                return Vec::new();
            };
            let u32_at = |o: usize| u32::from_le_bytes(file[o..o + 4].try_into().unwrap());
            // Signature + file header (24), then 112 bytes of optional header, 8 per directory.
            let directory = u32_at(0x3C) as usize + 24 + 112 + 3 * 8;
            let (start, len) = (base + u64::from(u32_at(directory)), u32_at(directory + 4));
            let Some((at, bytes)) = ranges
                .iter()
                .find(|(at, b)| start >= *at && start - *at < b.len() as u64)
            else {
                return Vec::new();
            };
            let from = (start - at) as usize;
            bytes[from..(from + len as usize).min(bytes.len())]
                .chunks_exact(12)
                .map(|c| {
                    std::array::from_fn(|i| {
                        u32::from_le_bytes(c[4 * i..4 * i + 4].try_into().unwrap())
                    })
                })
                .collect()
        }

        unsafe extern "system" fn function_entry(
            _process: HANDLE,
            address: u64,
        ) -> *mut core::ffi::c_void {
            TABLES.with_borrow(|tables| {
                let found = tables.iter().find_map(|(base, size, entries)| {
                    let rva = address.checked_sub(*base).filter(|rva| rva < size)? as u32;
                    let after = entries.partition_point(|e| e[0] <= rva);
                    let entry = entries.get(after.checked_sub(1)?)?;
                    (rva < entry[1]).then_some(*entry)
                });
                match found {
                    None => ptr::null_mut(),
                    Some(entry) => ENTRY.with(|slot| {
                        // SAFETY: only this thread touches the slot, and `dbghelp` holds no
                        // reference to the previous entry while it asks for the next one.
                        unsafe { *slot.get() = entry };
                        slot.get().cast()
                    }),
                }
            })
        }

        unsafe extern "system" fn module_base(_process: HANDLE, address: u64) -> u64 {
            TABLES.with_borrow(|tables| {
                tables
                    .iter()
                    .find(|(base, size, _)| address >= *base && address - *base < *size)
                    .map_or(0, |(base, ..)| *base)
            })
        }

        /// The sections of a PE file as loaded at `base` (unwind data is not in the dump).
        fn image(path: &str, base: u64) -> Vec<Range> {
            let Ok(file) = std::fs::read(path) else {
                return Vec::new();
            };
            let u16_at = |o: usize| u16::from_le_bytes(file[o..o + 2].try_into().unwrap());
            let u32_at = |o: usize| u32::from_le_bytes(file[o..o + 4].try_into().unwrap());
            let pe = u32_at(0x3C) as usize;
            let sections = usize::from(u16_at(pe + 6));
            let table = pe + 24 + usize::from(u16_at(pe + 20));
            (0..sections)
                .map(|i| {
                    let s = table + 40 * i;
                    let (rva, len, at) = (u32_at(s + 12), u32_at(s + 16), u32_at(s + 20));
                    let at = at as usize;
                    let end = (at + len as usize).min(file.len());
                    (base + u64::from(rva), file[at.min(end)..end].to_vec())
                })
                .collect()
        }

        unsafe extern "system" fn read_memory(
            _process: HANDLE,
            address: u64,
            buffer: *mut core::ffi::c_void,
            size: u32,
            read: *mut u32,
        ) -> i32 {
            MEMORY.with_borrow(|ranges| {
                for (start, bytes) in ranges {
                    let Some(offset) = address.checked_sub(*start) else {
                        continue;
                    };
                    if offset >= bytes.len() as u64 {
                        continue;
                    }
                    let offset = offset as usize;
                    let n = (bytes.len() - offset).min(size as usize);
                    // SAFETY: `dbghelp` passes a buffer of `size` bytes and a valid count
                    // pointer; `n <= size` and `offset + n <= bytes.len()`.
                    unsafe {
                        ptr::copy_nonoverlapping(bytes[offset..].as_ptr(), buffer.cast(), n);
                        *read = n as u32;
                    }
                    return 1;
                }
                0
            })
        }

        fn wide(s: &str) -> Vec<u16> {
            s.encode_utf16().chain([0]).collect()
        }

        fn from_wide(p: *const u16, len: usize) -> String {
            // SAFETY: the caller passes a pointer to at least `len` initialised UTF-16 units.
            String::from_utf16_lossy(unsafe { std::slice::from_raw_parts(p, len) })
        }

        /// `module!function (file:line)` of the instruction at `address`.
        fn describe(session: HANDLE, address: u64, modules: &[super::Module]) -> String {
            let module = modules
                .iter()
                .find(|m| address >= m.base && address - m.base < u64::from(m.size))
                .and_then(|m| std::path::Path::new(&m.path).file_stem())
                .map_or_else(|| "?".to_owned(), |s| s.to_string_lossy().into_owned());
            // `SYMBOL_INFOW` ends in a name array that continues past the struct.
            #[repr(C)]
            struct Symbol {
                info: SYMBOL_INFOW,
                name: [u16; 1024],
            }
            // SAFETY: both are plain C structs for which all-zero is a valid value.
            let mut symbol: Symbol = unsafe { std::mem::zeroed() };
            symbol.info.SizeOfStruct = size_of::<SYMBOL_INFOW>() as u32;
            symbol.info.MaxNameLen = 1024;
            let mut displacement = 0u64;
            let info = (&raw mut symbol).cast::<SYMBOL_INFOW>();
            // SAFETY: `info` points to a `SYMBOL_INFOW` followed by room for `MaxNameLen` units.
            let found = unsafe { SymFromAddrW(session, address, &mut displacement, info) };
            let name = if found != 0 {
                // SAFETY: the name starts at the `Name` field and has `NameLen` units.
                let start = unsafe { (&raw const (*info).Name).cast::<u16>() };
                from_wide(start, symbol.info.NameLen as usize)
            } else {
                format!("0x{address:x}")
            };
            // SAFETY: a plain C struct; all-zero is valid.
            let mut line: IMAGEHLP_LINEW64 = unsafe { std::mem::zeroed() };
            line.SizeOfStruct = size_of::<IMAGEHLP_LINEW64>() as u32;
            let mut column = 0u32;
            // SAFETY: valid out pointers for the duration of the call.
            let has_line =
                unsafe { SymGetLineFromAddrW64(session, address, &mut column, &mut line) };
            let source = if has_line != 0 {
                let mut len = 0;
                // SAFETY: `FileName` is a NUL-terminated string owned by `dbghelp`.
                while unsafe { *line.FileName.add(len) } != 0 {
                    len += 1;
                }
                format!(" ({}:{})", from_wide(line.FileName, len), line.LineNumber)
            } else {
                String::new()
            };
            format!("{module}!{name}{source}")
        }

        /// The crashed thread's frames, innermost first.
        pub(super) fn stack(dump: &Parsed) -> Vec<String> {
            let session = SESSION as HANDLE;
            MEMORY.with_borrow_mut(|ranges| {
                ranges.clone_from(&dump.memory);
                let mut tables = Vec::new();
                for m in &dump.modules {
                    let sections = image(&m.path, m.base);
                    let entries = exception_directory(&m.path, m.base, &sections);
                    tables.push((m.base, u64::from(m.size), entries));
                    ranges.extend(sections);
                }
                TABLES.set(tables);
            });
            // SAFETY: called before this process uses `dbghelp` for anything else; the test
            // runs one stack walk at a time on one thread.
            unsafe {
                SymSetOptions(SYMOPT_UNDNAME | SYMOPT_LOAD_LINES);
                assert_ne!(SymInitializeW(session, ptr::null(), 0), 0);
            }
            // PDBs are looked up from each image's debug record.
            for m in &dump.modules {
                let path = wide(&m.path);
                // SAFETY: `path` is NUL-terminated and outlives the call.
                unsafe {
                    SymLoadModuleExW(
                        session,
                        ptr::null_mut(),
                        path.as_ptr(),
                        ptr::null(),
                        m.base,
                        m.size,
                        ptr::null(),
                        0,
                    );
                }
            }

            assert!(dump.context.len() >= size_of::<CONTEXT>());
            // `CONTEXT` is 16-byte aligned; the bytes in the dump are not.
            #[repr(C, align(16))]
            struct Aligned(CONTEXT);
            // SAFETY: the dump holds the x64 `CONTEXT` of the fault (length checked above);
            // every bit pattern is valid for it.
            let mut context =
                Aligned(unsafe { ptr::read_unaligned(dump.context.as_ptr().cast::<CONTEXT>()) });
            // SAFETY: a plain C struct; all-zero is valid.
            let mut frame: STACKFRAME64 = unsafe { std::mem::zeroed() };
            frame.AddrPC.Offset = context.0.Rip;
            frame.AddrPC.Mode = AddrModeFlat;
            frame.AddrStack.Offset = context.0.Rsp;
            frame.AddrStack.Mode = AddrModeFlat;
            frame.AddrFrame.Offset = context.0.Rbp;
            frame.AddrFrame.Mode = AddrModeFlat;

            let mut frames = Vec::new();
            while frames.len() < 64 {
                // SAFETY: `frame` and `context` are valid for the call; the callbacks have the
                // required signatures, and the process and thread handles are only passed back.
                let more = unsafe {
                    StackWalk64(
                        u32::from(IMAGE_FILE_MACHINE_AMD64),
                        session,
                        ptr::null_mut(),
                        &mut frame,
                        (&raw mut context.0).cast(),
                        Some(read_memory),
                        Some(function_entry),
                        Some(module_base),
                        None,
                    )
                };
                let pc = frame.AddrPC.Offset;
                if more == 0 || pc == 0 {
                    break;
                }
                // A return address points after the call; step back into it for the line.
                let at = if frames.is_empty() { pc } else { pc - 1 };
                frames.push(describe(session, at, &dump.modules));
            }
            // SAFETY: ends the session started above.
            unsafe { SymCleanup(session) };
            assert!(!frames.is_empty(), "no frames");
            frames
        }
    }
}
