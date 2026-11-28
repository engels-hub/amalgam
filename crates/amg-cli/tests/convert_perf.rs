//! SCR-05 Done-when 5: `amg-cli convert` of a 1 GB / 20 M-triangle binary STL to 3MF in
//! under 15 s. Ignored by default (it writes more than 1 GB and needs several GB of memory);
//! run it in release, with the target directory on a disk with room:
//!
//! ```text
//! cargo nextest run -p amg-cli --release --run-ignored only -E 'binary(convert_perf)' --no-capture
//! ```
//!
//! The files go into a new directory under `AMG_CLI_PERF_DIR`, by default under the target
//! directory, and are removed afterwards.

#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers; a failure is a test failure"
)]

mod common;

use std::path::PathBuf;
use std::time::{Duration, Instant};

use common::{cli, json};

const BUDGET: Duration = Duration::from_secs(15);

#[test]
#[ignore = "1 GB benchmark; see the module documentation"]
fn convert_1gb_stl_to_3mf_within_budget() {
    if cfg!(debug_assertions) {
        panic!("run the benchmark with --release");
    }
    let base = std::env::var_os("AMG_CLI_PERF_DIR")
        .map_or_else(|| PathBuf::from(env!("CARGO_TARGET_TMPDIR")), PathBuf::from);
    std::fs::create_dir_all(&base).unwrap();
    // Removed when it goes out of scope, also if an assertion fails.
    let dir = tempfile::tempdir_in(&base).unwrap();
    let stl = dir.path().join("torus-20m.stl");
    common::write_torus_stl(&stl, 4000, 2500);
    let size = std::fs::metadata(&stl).unwrap().len();
    assert_eq!(size, 1_000_000_084);

    let threemf = dir.path().join("torus-20m.3mf");
    let start = Instant::now();
    let out = cli(dir.path())
        .arg("convert")
        .arg(&stl)
        .arg(&threemf)
        .arg("--json")
        .assert()
        .success()
        .get_output()
        .clone();
    let wall = start.elapsed();
    let summary = json(&out, "export_summary");
    eprintln!(
        "[perf] convert: {size} bytes STL -> {} bytes 3MF, {} triangles, wall {wall:.2?} \
         (inside the command {:.0} ms), budget {BUDGET:?}; files in {}",
        summary["bytes"],
        summary["triangles"],
        summary["millis"].as_f64().unwrap(),
        dir.path().display()
    );
    assert_eq!(summary["triangles"], 20_000_000);
    assert!(wall < BUDGET, "{wall:?}");
}
