//! What the SCR-05 test binaries share: the SCR-07 fixture designs, running `amg-cli`, and a
//! mesh of any size.

#![allow(dead_code, reason = "each test binary uses a part of it")]

/// The fixture designs of SCR-07, the same ones `amg-script` tests its reports on.
#[path = "../../../amg-script/tests/common/mod.rs"]
pub mod fixtures;

use std::io::{BufWriter, Write};
use std::path::Path;
use std::process::Output;

use amg_core::Point3;
use amg_mesh::IndexedMesh;
use assert_cmd::Command;
use serde_json::Value;

/// `amg-cli` logging into `dir`, without `AMG_LOG`.
pub fn cli(dir: &Path) -> Command {
    let mut c = Command::new(assert_cmd::cargo::cargo_bin!("amg-cli"));
    c.env("AMG_LOG_DIR", dir.join("logs")).env_remove("AMG_LOG");
    c
}

pub fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

/// Standard output as one JSON document (anything else around it fails the parse) that
/// matches the snapshot `amg-script/tests/schema/<schema>.json`.
pub fn json(out: &Output, schema: &str) -> Value {
    let value: Value = serde_json::from_slice(&out.stdout).unwrap_or_else(|e| {
        panic!(
            "stdout is not JSON ({e}):\n{}\n--- stderr:\n{}",
            text(&out.stdout),
            text(&out.stderr)
        )
    });
    let path = format!(
        "{}/../amg-script/tests/schema/{schema}.json",
        env!("CARGO_MANIFEST_DIR")
    );
    let snapshot: Value = serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    let mismatches = fixtures::schema::check(&snapshot, &value);
    assert!(
        mismatches.is_empty(),
        "{schema}: {mismatches:#?}\n{value:#}"
    );
    value
}

/// A point of a closed torus on an `nu` × `nv` grid, rounded to `f32` like STL stores it.
fn torus_point(nu: u32, nv: u32, i: u32, j: u32) -> [f32; 3] {
    let u = std::f64::consts::TAU * f64::from(i % nu) / f64::from(nu);
    let v = std::f64::consts::TAU * f64::from(j % nv) / f64::from(nv);
    let ring = 100.0 + 30.0 * v.cos();
    [
        (ring * u.cos()) as f32,
        (ring * u.sin()) as f32,
        (30.0 * v.sin()) as f32,
    ]
}

/// The torus as a mesh of `2 * nu * nv` outward oriented triangles.
pub fn torus(nu: u32, nv: u32) -> IndexedMesh {
    let mut positions = Vec::with_capacity((nu * nv) as usize);
    let mut triangles = Vec::with_capacity((2 * nu * nv) as usize);
    for i in 0..nu {
        for j in 0..nv {
            let [x, y, z] = torus_point(nu, nv, i, j);
            positions.push(Point3::new(f64::from(x), f64::from(y), f64::from(z)));
            let at = |i: u32, j: u32| (i % nu) * nv + (j % nv);
            let (a, b) = (at(i, j), at(i + 1, j));
            let (c, d) = (at(i + 1, j + 1), at(i, j + 1));
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }
    IndexedMesh::new(positions, triangles).unwrap()
}

/// The same torus streamed into a binary STL file of `84 + 100 * nu * nv` bytes.
pub fn write_torus_stl(path: &Path, nu: u32, nv: u32) {
    let mut w = BufWriter::with_capacity(1 << 20, std::fs::File::create(path).unwrap());
    w.write_all(&[0u8; 80]).unwrap();
    w.write_all(&(2 * nu * nv).to_le_bytes()).unwrap();
    for i in 0..nu {
        for j in 0..nv {
            let a = torus_point(nu, nv, i, j);
            let b = torus_point(nu, nv, i + 1, j);
            let c = torus_point(nu, nv, i + 1, j + 1);
            let d = torus_point(nu, nv, i, j + 1);
            for triangle in [[a, b, c], [a, c, d]] {
                let mut record = [0u8; 50];
                // The normal stays zero: readers compute it.
                let coords = triangle.iter().flatten();
                for (slot, x) in record[12..48].chunks_exact_mut(4).zip(coords) {
                    slot.copy_from_slice(&x.to_le_bytes());
                }
                w.write_all(&record).unwrap();
            }
        }
    }
    w.flush().unwrap();
}
