//! What the SCR-11 test binaries share: the `amg-cli` executable and the repository root at
//! run time. Both also work from a nextest archive extracted elsewhere (the CI `golden` job),
//! where the paths baked in at compile time no longer exist.

#![allow(dead_code, reason = "each test binary uses a part of it")]

use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};

/// The `amg-cli` binary: nextest's run-time variable (an extracted archive), else Cargo's.
pub fn cli_exe() -> PathBuf {
    ["NEXTEST_BIN_EXE_amg-cli", "NEXTEST_BIN_EXE_amg_cli"]
        .into_iter()
        .find_map(std::env::var_os)
        .map_or_else(
            || PathBuf::from(env!("CARGO_BIN_EXE_amg-cli")),
            PathBuf::from,
        )
}

/// The workspace root: from `CARGO_MANIFEST_DIR` at run time (nextest remaps it with
/// `--workspace-remap`), else at compile time.
pub fn repo_root() -> PathBuf {
    let manifest = std::env::var_os("CARGO_MANIFEST_DIR")
        .map_or_else(|| PathBuf::from(env!("CARGO_MANIFEST_DIR")), PathBuf::from);
    manifest
        .parent()
        .and_then(Path::parent)
        .expect("crates/amg-cli is two levels down")
        .to_owned()
}

/// `amg-cli run` of `script` with `args`, logging into `dir`.
pub fn run_command(script: &Path, args: &[String], dir: &Path) -> Command {
    let mut c = Command::new(cli_exe());
    c.arg("run")
        .arg(script)
        .arg("--")
        .args(args)
        .env("AMG_LOG_DIR", dir.join("logs"))
        .env_remove("AMG_LOG")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    c
}

/// Runs `script` to completion.
pub fn run_script(script: &Path, args: &[String], dir: &Path) -> Output {
    run_command(script, args, dir).output().unwrap()
}
