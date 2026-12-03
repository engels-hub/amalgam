//! FEM-02 Done-when 5: one TBB in a process that uses both Manifold (amg-mesh `manifold`, via
//! amg-manifold-sys) and fTetWild (amg-tetwild-sys). Both link the static `tbb12` of the same vcpkg install tree
//! (triplet x64-windows-amg, static libraries), so the process must hold no TBB DLL at all;
//! the test runs a Manifold boolean and an fTetWild meshing, then lists the loaded modules.
#![cfg(all(windows, feature = "tetwild"))]
#![allow(
    clippy::unwrap_used,
    clippy::expect_used,
    reason = "test helpers: a failure is a test failure"
)]

use std::process::Command;

fn cube(o: f64, s: f64) -> (Vec<f64>, Vec<u64>) {
    let mut v = Vec::new();
    for i in 0..8 {
        v.extend([
            o + s * f64::from(i & 1),
            o + s * f64::from((i >> 1) & 1),
            o + s * f64::from((i >> 2) & 1),
        ]);
    }
    let f: Vec<u64> = [
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ]
    .into_iter()
    .flatten()
    .collect();
    (v, f)
}

/// Module (DLL) file names loaded in this process, from `tasklist /M` (no Windows API binding
/// needed).
fn loaded_modules() -> Vec<String> {
    let out = Command::new("tasklist")
        .args([
            "/M",
            "/FI",
            &format!("PID eq {}", std::process::id()),
            "/FO",
            "CSV",
            "/NH",
        ])
        .output()
        .expect("run tasklist");
    let text = String::from_utf8_lossy(&out.stdout);
    // "image","pid","mod1.dll,mod2.dll,..."
    let line = text
        .lines()
        .find(|l| !l.trim().is_empty())
        .unwrap_or_default();
    let fields: Vec<&str> = line.split("\",\"").collect();
    fields
        .get(2)
        .map(|m| {
            m.trim_end_matches('"')
                .split(',')
                .map(|s| s.trim().to_ascii_lowercase())
                .filter(|s| !s.is_empty())
                .collect()
        })
        .unwrap_or_default()
}

#[test]
fn one_tbb_with_manifold_and_ftetwild() {
    // Manifold (TBB-parallel boolean) through amg-mesh.
    let (va, fa) = cube(0.0, 10.0);
    let (vb, fb) = cube(5.0, 10.0);
    let mesh = |v: &[f64], f: &[u64]| {
        amg_mesh::IndexedMesh::new(
            v.chunks(3)
                .map(|c| amg_core::Point3::new(c[0], c[1], c[2]))
                .collect(),
            f.chunks(3)
                .map(|c| [c[0] as u32, c[1] as u32, c[2] as u32])
                .collect(),
        )
        .expect("cube mesh")
    };
    let (u, _) = amg_mesh::boolean(
        amg_mesh::BoolOp::Union,
        &mesh(&va, &fa),
        &mesh(&vb, &fb),
        &amg_mesh::BoolOpts::default(),
        &amg_jobs::JobCtx::detached(),
    )
    .expect("Manifold union");
    assert!(u.tris.len() > 12);

    // fTetWild (TBB-parallel meshing).
    let verts: Vec<[f64; 3]> = va.chunks(3).map(|c| [c[0], c[1], c[2]]).collect();
    let tris: Vec<[u32; 3]> = fa
        .chunks(3)
        .map(|c| [c[0] as u32, c[1] as u32, c[2] as u32])
        .collect();
    let out = amg_tetwild_sys::tetrahedralize(
        &verts,
        &tris,
        &amg_tetwild_sys::Params::default(),
        None,
        &|| false,
        &|_, _| {},
    )
    .expect("fTetWild");
    assert!(!out.tets.is_empty());

    let modules = loaded_modules();
    eprintln!("{} modules: {}", modules.len(), modules.join(", "));
    // The listing works: mpir.dll (fTetWild's GMP, the one dynamic dependency) is there.
    assert!(
        modules.iter().any(|m| m == "mpir.dll"),
        "module listing failed or mpir.dll not loaded: {modules:?}"
    );
    let tbb: Vec<&String> = modules.iter().filter(|m| m.contains("tbb")).collect();
    assert!(
        tbb.is_empty(),
        "TBB DLLs loaded (expected one static TBB): {tbb:?}"
    );
}
