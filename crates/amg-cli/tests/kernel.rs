//! SCR-08: `amg-cli kernel replay | promote | harness`.
//!
//! Done-when 1: `replay_prints_one_line_per_kh01_dump`,
//! `replay_json_is_the_replay_report_serialisation`, `replay_exit_code_follows_the_outcomes` and
//! `replay_survives_a_dump_that_crashes_the_kernel`. Done-when 2:
//! `promote_writes_the_same_case_as_the_library`. Done-when 3:
//! `harness_report_equals_the_examples_and_counts_an_injected_crash`. (Done-when 4, the examples
//! are kept, is what makes that comparison possible.) The tests that need the kernel are built
//! with `--features occt` only.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers; a failure is a test failure"
)]

mod common;

use std::io::{BufRead, BufReader, Write};
use std::process::{Command, ExitStatus, Stdio};
use std::time::{Duration, Instant};

use amg_brep::robust::corpus::case::{Case, Inject};
use amg_brep::robust::corpus::fillet::{FilletGenCase, FilletGenerator};
use amg_brep::robust::corpus::harness::{PHASE_PREFIX, Request, Strategy};
use common::cli;
#[cfg(feature = "occt")]
use common::text;
use predicates::prelude::*;

#[test]
fn bad_usage_exits_2() {
    let dir = tempfile::tempdir().unwrap();
    let cases: [&[&str]; 6] = [
        &["kernel", "replay"],
        &["kernel", "replay", "--jsn", "x"],
        &["kernel", "promote", "dump", "--corpus", "c"],
        &["kernel", "harness", "--strategy", "best"],
        &["kernel", "harness", "--timeout-s", "-1"],
        &["kernel"],
    ];
    for args in cases {
        cli(dir.path()).args(args).assert().code(2).stdout("");
    }
}

#[test]
fn help_hides_the_workers_and_the_fault_injection() {
    let dir = tempfile::tempdir().unwrap();
    cli(dir.path())
        .args(["kernel", "--help"])
        .assert()
        .success()
        .stdout(predicate::str::contains("replay"))
        .stdout(predicate::str::contains("promote"))
        .stdout(predicate::str::contains("-worker").not());
    cli(dir.path())
        .args(["kernel", "harness", "--help"])
        .assert()
        .success()
        .stdout(predicate::str::contains("--inject").not());
}

#[test]
fn harness_errors_exit_1_with_nothing_on_stdout() {
    let dir = tempfile::tempdir().unwrap();
    let missing = dir.path().join("no-such-file.toml");
    for flag in ["--seeds", "--baseline"] {
        cli(dir.path())
            .args(["kernel", "harness", "--json", flag])
            .arg(&missing)
            .assert()
            .code(1)
            .stdout("")
            .stderr(predicate::str::contains("no-such-file.toml"));
    }
    cli(dir.path())
        .args(["kernel", "harness", "--limit", "0", "--inject-hang", "nope"])
        .assert()
        .code(1)
        .stdout("")
        .stderr(predicate::str::contains("nope"));
}

/// Starts a worker, waits for it to be inside a hanging case when `hang`, closes its input
/// and returns how it ended.
fn close_a_worker(hang: bool) -> (ExitStatus, Duration) {
    let mut child = Command::new(env!("CARGO_BIN_EXE_amg-cli"))
        .args(["kernel", "harness-worker"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    let mut stdout = BufReader::new(child.stdout.take().unwrap());
    if hang {
        let mut case = Case::synthetic(FilletGenCase {
            generator: FilletGenerator::PrismVerticalEdges,
            seed: 0,
        });
        case.inject = Some(Inject::Hang);
        let request = Request {
            index: 0,
            strategy: Strategy::Raw,
            case,
        };
        writeln!(stdin, "{}", serde_json::to_string(&request).unwrap()).unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        stdout.read_line(&mut line).unwrap();
        assert!(line.starts_with(PHASE_PREFIX), "{line}");
    }
    let closed = Instant::now();
    drop(stdin);
    loop {
        if let Some(status) = child.try_wait().unwrap() {
            return (status, closed.elapsed());
        }
        if closed.elapsed() > Duration::from_secs(30) {
            child.kill().unwrap();
            panic!("the worker outlived its input");
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn a_harness_worker_ends_with_its_input_even_inside_a_hanging_case() {
    let (status, after) = close_a_worker(false);
    assert!(status.success(), "{status}");
    assert!(after < Duration::from_secs(10), "{after:?}");
    let (status, after) = close_a_worker(true);
    eprintln!("[orphan] hanging worker ended {after:?} after its input closed: {status}");
    assert_eq!(status.code(), Some(1));
    assert!(after < Duration::from_secs(10), "{after:?}");
}

#[cfg(not(feature = "occt"))]
#[test]
fn replay_and_promote_say_that_they_need_occt() {
    let dir = tempfile::tempdir().unwrap();
    let args: [&[&str]; 2] = [
        &["kernel", "replay", "--json", "dump"],
        &["kernel", "promote", "dump", "--corpus", "c", "--id", "a/b"],
    ];
    for args in args {
        cli(dir.path())
            .args(args)
            .assert()
            .code(1)
            .stdout("")
            .stderr(predicate::str::contains("--features occt"));
    }
}

#[cfg(feature = "occt")]
mod kh01;

#[cfg(feature = "occt")]
mod occt {
    use std::collections::BTreeMap;
    use std::path::{Path, PathBuf};
    use std::process::Output;

    use amg_brep::capture::{
        CaptureConfig, FailureClass, FailureInfo, FailureRecorder, KernelOp, ReplayOutcome,
        ReplayReport, promote, read_manifest, replay,
    };
    use amg_brep::robust::corpus::case::{ExpectOutcome, load_case_dir};
    use amg_brep::robust::corpus::harness::Outcome;
    use amg_brep::{KernelConfig, OcctKernel, Plane, Vec3};
    use serde_json::Value;

    use super::kh01::dumps::{occt, record_every_op};
    use super::*;

    fn run(dir: &Path, args: &[&std::ffi::OsStr], code: i32) -> Output {
        cli(dir).args(args).assert().code(code).get_output().clone()
    }

    macro_rules! args {
        ($($a:expr),* $(,)?) => { &[$(std::ffi::OsStr::new($a)),*] };
    }

    fn lines(out: &Output) -> Vec<String> {
        text(&out.stdout).lines().map(str::to_owned).collect()
    }

    fn name(dump: &Path) -> String {
        dump.file_name().unwrap().to_string_lossy().into_owned()
    }

    fn reports(out: &Output) -> Vec<(String, ReplayReport)> {
        lines(out)
            .into_iter()
            .map(|l| {
                let r: ReplayReport = serde_json::from_str(&l)
                    .unwrap_or_else(|e| panic!("not a ReplayReport ({e}): {l}"));
                (l, r)
            })
            .collect()
    }

    /// Done-when 1, text form.
    #[test]
    fn replay_prints_one_line_per_kh01_dump() {
        let dir = tempfile::tempdir().unwrap();
        let capture = dir.path().join("capture");
        let dumps = record_every_op(&capture);
        assert_eq!(dumps.len(), 19);
        let out = run(
            dir.path(),
            args!["kernel", "replay", capture.as_os_str()],
            0,
        );
        let all = lines(&out);
        assert_eq!(all.len(), dumps.len(), "{all:#?}");
        for (line, dump) in all.iter().zip(&dumps) {
            let mut columns = line.split('\t');
            assert_eq!(columns.next(), Some(name(dump).as_str()), "{line}");
            // The two injected faults succeed on the real kernel.
            // (Names are `<UTC>Z_<op>_<hash>`; `plane_section` is another op.)
            let injected = line.contains("Z_mirrored_") || line.contains("Z_section_");
            let want = if injected {
                "NowSucceeds"
            } else {
                "Reproduced"
            };
            assert_eq!(columns.next(), Some(want), "{line}");
        }
        let err = text(&out.stderr);
        assert!(
            err.contains(
                "19 dump(s): 17 reproduced, 0 different failure, 2 now succeed, 0 unreadable"
            ),
            "{err}"
        );
        // Single dumps as arguments, in the order given.
        let out = run(
            dir.path(),
            args![
                "kernel",
                "replay",
                dumps[3].as_os_str(),
                dumps[1].as_os_str()
            ],
            0,
        );
        let two = lines(&out);
        assert_eq!(two.len(), 2);
        assert!(two[0].starts_with(&name(&dumps[3])) && two[1].starts_with(&name(&dumps[1])));
    }

    /// Done-when 1, `--json`.
    #[test]
    fn replay_json_is_the_replay_report_serialisation() {
        let dir = tempfile::tempdir().unwrap();
        let capture = dir.path().join("capture");
        let dumps = record_every_op(&capture);
        let kernel = OcctKernel::new(KernelConfig::default());
        for extra in [None, Some("--in-process")] {
            let mut a = vec![
                std::ffi::OsStr::new("kernel"),
                "replay".as_ref(),
                "--json".as_ref(),
                capture.as_os_str(),
            ];
            a.extend(extra.map(std::ffi::OsStr::new));
            let out = run(dir.path(), &a, 0);
            let got_all = reports(&out);
            assert_eq!(got_all.len(), dumps.len());
            for ((line, got), dump) in got_all.iter().zip(&dumps) {
                // Exactly KH-01's serialisation: no key added, dropped or renamed.
                assert_eq!(&serde_json::to_string(got).unwrap(), line);
                let mut want = replay(dump, &kernel, &Default::default()).unwrap();
                want.millis = got.millis;
                assert_eq!(got, &want, "{extra:?}");
            }
        }
        // The other replay modes reach the library too.
        for mode in ["--validate", "--robust"] {
            let out = run(
                dir.path(),
                args!["kernel", "replay", "--json", mode, capture.as_os_str()],
                0,
            );
            assert_eq!(reports(&out).len(), dumps.len(), "{mode}");
        }
    }

    /// Done-when 1, exit codes.
    #[test]
    fn replay_exit_code_follows_the_outcomes() {
        let dir = tempfile::tempdir().unwrap();
        let capture = dir.path().join("capture");
        let recorder = FailureRecorder::new(CaptureConfig::in_dir(&capture)).unwrap();
        let op = |x: f64| KernelOp::MakeBox {
            frame: Plane::XY,
            size: Vec3::new(x, 1.0, 1.0),
        };
        let record = |x: f64, class: FailureClass| {
            let id = recorder
                .record(&op(x), &[], &FailureInfo::new(class, "made up"), &[])
                .unwrap();
            capture.join(id)
        };
        let succeeds = record(1.0, FailureClass::Crash);
        let reproduces = record(0.0, FailureClass::InvalidInput);
        let out = run(
            dir.path(),
            args!["kernel", "replay", "--json", capture.as_os_str()],
            0,
        );
        assert_eq!(reports(&out).len(), 2);

        // A different failure: 1.
        let differs = record(-1.0, FailureClass::Other);
        let out = run(
            dir.path(),
            args!["kernel", "replay", "--json", capture.as_os_str()],
            1,
        );
        let got = reports(&out);
        assert_eq!(got.len(), 3);
        for (_, r) in &got {
            let differs_here = r.dump == differs;
            assert_eq!(
                matches!(r.outcome, ReplayOutcome::DifferentFailure(_)),
                differs_here,
                "{r:?}"
            );
        }

        // An unreadable dump: 1, named on stderr, and the others are still replayed.
        std::fs::write(succeeds.join("manifest.json"), "{").unwrap();
        for extra in ["--json", "--in-process"] {
            let out = run(
                dir.path(),
                args![
                    "kernel",
                    "replay",
                    extra,
                    succeeds.as_os_str(),
                    reproduces.as_os_str()
                ],
                1,
            );
            assert_eq!(lines(&out).len(), 1, "{}", text(&out.stdout));
            let err = text(&out.stderr);
            assert!(
                err.contains(&name(&succeeds)) && err.contains("manifest"),
                "{err}"
            );
        }

        // A path that is no directory: 1.
        let missing = dir.path().join("missing");
        let out = run(
            dir.path(),
            args!["kernel", "replay", "--json", missing.as_os_str()],
            1,
        );
        assert_eq!(text(&out.stdout), "");
        assert!(text(&out.stderr).contains("is not a dump or capture directory"));
    }

    /// A replay that fails in the child process (here: an input that does not load) is reported
    /// as such, not as a crash of the kernel.
    #[test]
    fn replay_in_a_child_tells_an_error_from_a_crash() {
        let dir = tempfile::tempdir().unwrap();
        let dumps = record_every_op(&dir.path().join("capture"));
        let boolean = dumps
            .iter()
            .find(|d| name(d).contains("_boolean_"))
            .unwrap();
        std::fs::write(boolean.join("inputs/0.brep"), "not a brep").unwrap();
        let out = run(
            dir.path(),
            args!["kernel", "replay", "--json", boolean.as_os_str()],
            1,
        );
        assert_eq!(text(&out.stdout), "");
        let err = text(&out.stderr);
        assert!(
            err.contains("without a report") && !err.contains("Crash"),
            "{err}"
        );
    }

    /// `boolean_stack-0005` is an access violation inside OCCT's `MakeFillet` (KH-02, KH-09).
    #[test]
    fn replay_survives_a_dump_that_crashes_the_kernel() {
        let dir = tempfile::tempdir().unwrap();
        let capture = dir.path().join("capture");
        let recorder = FailureRecorder::new(CaptureConfig::in_dir(&capture)).unwrap();
        let case = Case::synthetic(FilletGenCase {
            generator: FilletGenerator::BooleanStack,
            seed: 5,
        });
        let p = case
            .prepare(&OcctKernel::new(KernelConfig::default()))
            .unwrap();
        let inputs: Vec<_> = p.inputs.iter().collect();
        let crash = FailureInfo::new(FailureClass::Crash, "recovered");
        let crashing = recorder.record(&p.op, &inputs, &crash, &[]).unwrap();
        let ordinary = recorder
            .record(
                &KernelOp::MakeSphere {
                    frame: Plane::XY,
                    radius: 0.0,
                },
                &[],
                &FailureInfo::new(FailureClass::InvalidInput, "radius"),
                &[],
            )
            .unwrap();
        let out = run(
            dir.path(),
            args![
                "kernel",
                "replay",
                "--json",
                capture.join(&crashing).as_os_str(),
                capture.join(&ordinary).as_os_str()
            ],
            0,
        );
        let got = reports(&out);
        assert_eq!(got.len(), 2);
        let ReplayOutcome::Reproduced(info) = &got[0].1.outcome else {
            panic!("{:?}", got[0].1);
        };
        assert_eq!(info.class, FailureClass::Crash);
        if cfg!(windows) {
            assert!(info.message.contains("0xc0000005"), "{}", info.message);
        }
        assert!(matches!(got[1].1.outcome, ReplayOutcome::Reproduced(_)));
    }

    /// Every file under `root`, by relative path.
    fn tree(root: &Path) -> BTreeMap<PathBuf, Vec<u8>> {
        let mut files = BTreeMap::new();
        let mut dirs = vec![root.to_path_buf()];
        while let Some(dir) = dirs.pop() {
            for entry in std::fs::read_dir(dir).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    dirs.push(path);
                } else {
                    files.insert(
                        path.strip_prefix(root).unwrap().to_path_buf(),
                        std::fs::read(&path).unwrap(),
                    );
                }
            }
        }
        files
    }

    /// Done-when 2: the dumps, ids and expectations of KH-01's `promote_writes_a_corpus_case`
    /// (and every other dump), each against the library's case byte for byte.
    #[test]
    fn promote_writes_the_same_case_as_the_library() {
        let dir = tempfile::tempdir().unwrap();
        let dumps = record_every_op(&dir.path().join("capture"));
        let by_cli = dir.path().join("cli");
        let by_library = dir.path().join("library");
        let of = |kind: &str| {
            dumps
                .iter()
                .find(|d| name(d).contains(&format!("_{kind}_")))
                .unwrap()
        };
        let boolean = (of("boolean"), "bool/promoted/solid-face-fuse".to_owned());
        let mirrored = (of("mirrored"), "misc/mirror".to_owned());
        let mut cases: Vec<(&PathBuf, String)> = vec![boolean.clone(), mirrored.clone()];
        cases.extend(
            dumps
                .iter()
                .map(|d| (d, format!("all/{}", read_manifest(d).unwrap().op.kind()))),
        );
        for (dump, id) in cases {
            let out = run(
                dir.path(),
                args![
                    "kernel",
                    "promote",
                    dump.as_os_str(),
                    "--corpus",
                    by_cli.as_os_str(),
                    "--id",
                    &id
                ],
                0,
            );
            let case = PathBuf::from(text(&out.stdout).trim_end());
            let want = promote(dump, &by_library, &id, &occt()).unwrap();
            assert_eq!(
                case.strip_prefix(&by_cli).unwrap(),
                want.strip_prefix(&by_library).unwrap()
            );
            let files = tree(&case);
            assert!(files.contains_key(Path::new("case.toml")), "{id}");
            assert_eq!(files, tree(&want), "{id}");
        }
        // What KH-01's test asserts about its two cases.
        let loaded = |id: &str| load_case_dir(&by_cli.join(id)).unwrap();
        let case = loaded(&boolean.1);
        assert_eq!(case.expect.outcome, ExpectOutcome::CleanFailure);
        assert_eq!(case.expect.failure_class, Some(FailureClass::NotDone));
        assert!(case.source.starts_with("promoted:"));
        assert!(by_cli.join(&boolean.1).join("inputs/1.brep").is_file());
        assert_eq!(loaded(&mirrored.1).expect.outcome, ExpectOutcome::Success);

        // `--json`: one document and nothing else.
        let out = run(
            dir.path(),
            args![
                "kernel",
                "promote",
                mirrored.0.as_os_str(),
                "--corpus",
                by_cli.as_os_str(),
                "--id",
                "json/mirror",
                "--json"
            ],
            0,
        );
        let value: Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(value["schema"], 1);
        assert_eq!(value["id"], "json/mirror");
        let case = PathBuf::from(value["case"].as_str().unwrap());
        assert_eq!(case, by_cli.join("json").join("mirror"));

        // A bad id and an existing case: 1, nothing written.
        let before = tree(&by_cli);
        for id in ["../escape", "misc/mirror"] {
            let out = run(
                dir.path(),
                args![
                    "kernel",
                    "promote",
                    mirrored.0.as_os_str(),
                    "--corpus",
                    by_cli.as_os_str(),
                    "--id",
                    id,
                    "--json"
                ],
                1,
            );
            assert_eq!(text(&out.stdout), "", "{id}");
            assert!(text(&out.stderr).contains("cannot promote"), "{id}");
        }
        assert_eq!(tree(&by_cli), before);
        assert!(!dir.path().join("escape").exists());
    }

    /// The report without what differs between two runs of the same cases.
    fn without_timings(mut value: Value) -> Value {
        fn strip(v: &mut Value) {
            match v {
                Value::Object(map) => {
                    for key in ["created_utc", "millis", "p50_ms", "p95_ms"] {
                        map.remove(key);
                    }
                    map.values_mut().for_each(strip);
                }
                Value::Array(items) => items.iter_mut().for_each(strip),
                _ => {}
            }
        }
        strip(&mut value);
        value
    }

    fn read_json(path: &Path) -> Value {
        serde_json::from_slice(&std::fs::read(path).unwrap()).unwrap()
    }

    /// The `kernel-harness` example of `amg-brep`, which cargo builds with these tests (see
    /// `Cargo.toml`).
    fn example() -> PathBuf {
        let path = Path::new(env!("CARGO_BIN_EXE_amg-cli"))
            .parent()
            .unwrap()
            .join("examples")
            .join(format!(
                "kernel-harness-reference{}",
                std::env::consts::EXE_SUFFIX
            ));
        assert!(
            path.is_file(),
            "{} is missing; build it with `cargo build -p amg-cli --features occt --examples`",
            path.display()
        );
        path
    }

    /// Done-when 3.
    #[test]
    fn harness_report_equals_the_examples_and_counts_an_injected_crash() {
        let dir = tempfile::tempdir().unwrap();
        let ours = dir.path().join("cli.json");
        let theirs = dir.path().join("example.json");
        let selection = ["--tag", "smoke", "--strategy", "all"];
        let out = cli(dir.path())
            .args(["kernel", "harness", "--json"])
            .args(selection)
            .arg("--report")
            .arg(&ours)
            .env_remove("AMG_TESTDATA_DIR")
            .assert()
            .success()
            .get_output()
            .clone();
        let status = Command::new(example())
            .arg("run")
            .args(selection)
            .arg("--report")
            .arg(&theirs)
            .env_remove("AMG_TESTDATA_DIR")
            .stdout(Stdio::null())
            .status()
            .unwrap();
        assert!(status.success(), "{status}");
        let report = read_json(&ours);
        // Standard output is the report and nothing else.
        assert_eq!(
            serde_json::from_slice::<Value>(&out.stdout).unwrap(),
            report
        );
        let cases = report["cases"].as_array().unwrap();
        eprintln!("[harness] {} smoke records", cases.len());
        assert!(cases.len() >= 60, "{} records", cases.len());
        assert_eq!(
            without_timings(report.clone()),
            without_timings(read_json(&theirs))
        );
        assert!(text(&out.stderr).contains("records in"));

        // An access violation in one case: a `Crash` record, and the run goes on.
        let victim = cases[0]["id"].as_str().unwrap();
        let injected = dir.path().join("injected.json");
        let out = cli(dir.path())
            .args(["kernel", "harness", "--jobs", "1"])
            .args(selection)
            .args(["--inject-access-violation", victim])
            .arg("--report")
            .arg(&injected)
            .env_remove("AMG_TESTDATA_DIR")
            .assert()
            .success()
            .get_output()
            .clone();
        assert!(
            text(&out.stdout).starts_with("| set |"),
            "{}",
            text(&out.stdout)
        );
        let injected = without_timings(read_json(&injected));
        let got = injected["cases"].as_array().unwrap();
        let want = without_timings(report.clone());
        let want = want["cases"].as_array().unwrap();
        assert_eq!(got.len(), want.len());
        let mut crashed = 0;
        for (g, w) in got.iter().zip(want) {
            if g["id"] == victim {
                assert_eq!(
                    g["outcome"],
                    serde_json::to_value(Outcome::Crash).unwrap(),
                    "{g:#}"
                );
                assert_eq!(g["passed"], false);
                let message = g["message"].as_str().unwrap();
                if cfg!(windows) {
                    assert!(message.contains("0xc0000005"), "{message}");
                }
                crashed += 1;
            } else {
                assert_eq!(g, w);
            }
        }
        // The victim runs once per strategy.
        assert_eq!(crashed, 2);

        // Against the first run as a baseline, the crash is a regression: exit 1.
        let baseline = dir.path().join("baseline.toml");
        let id = ["--id", victim, "--strategy", "raw"];
        cli(dir.path())
            .args(["kernel", "harness"])
            .args(id)
            .arg("--write-baseline")
            .arg(&baseline)
            .assert()
            .success();
        cli(dir.path())
            .args(["kernel", "harness", "--json"])
            .args(id)
            .args(["--inject-access-violation", victim])
            .arg("--baseline")
            .arg(&baseline)
            .assert()
            .code(1)
            .stderr(predicate::str::contains(format!("REGRESSION {victim}")));
    }
}
