//! Links the vcpkg-built fTetWild (`amg_tetwild`: the C wrapper, fTetWild, geogram and the
//! predicates in one static library), spdlog, fmt, oneTBB and MPIR (a DLL, LGPL, ADR-012).
//!
//! Only active with the `native` feature. No CMake or downloads happen here: the libraries come
//! from `vcpkg install` in manifest mode (repo `vcpkg.json`, overlay ports `ports/ftetwild` and
//! `ports/mpir`, triplet `x64-windows-amg`), exactly like `amg-manifold-sys`.
//!
//! Lookup of the vcpkg install tree (the directory that holds `<triplet>/lib`):
//! 1. `AMG_VCPKG_INSTALLED`;
//! 2. `<workspace>/vcpkg_installed` (the manifest-mode default, used by CI).
//!
//! The triplet is `AMG_VCPKG_TRIPLET`, else `VCPKG_DEFAULT_TRIPLET`, else `x64-windows-amg` on
//! Windows and `x64-linux` elsewhere.
//!
//! `mpir.dll` is copied next to the binaries of the current profile (`target/<profile>`,
//! `deps/`, `examples/`) so tests and the app start without a PATH change.
//!
//! The pinned `amg_tetwild.h` is scanned for every function `src/lib.rs` declares and for the
//! API version, so a port change that renames one fails here instead of at link time.

use std::env;
use std::fs;
use std::path::{Path, PathBuf};

/// Must equal `AMG_FTW_API_VERSION` in `ports/ftetwild/wrapper/amg_tetwild.h`.
const API_VERSION: &str = "1";

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-changed=src/tetgen.rs");
    println!("cargo:rerun-if-env-changed=AMG_VCPKG_INSTALLED");
    println!("cargo:rerun-if-env-changed=AMG_VCPKG_TRIPLET");
    println!("cargo:rerun-if-env-changed=VCPKG_DEFAULT_TRIPLET");
    if env::var_os("CARGO_FEATURE_NATIVE").is_none() {
        return;
    }
    let manifest = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap_or_default());
    let installed = env::var_os("AMG_VCPKG_INSTALLED")
        .map(PathBuf::from)
        .unwrap_or_else(|| manifest.join("../../vcpkg_installed"));
    let windows = env::var("CARGO_CFG_TARGET_OS").is_ok_and(|os| os == "windows");
    let triplet = env::var("AMG_VCPKG_TRIPLET")
        .or_else(|_| env::var("VCPKG_DEFAULT_TRIPLET"))
        .unwrap_or_else(|_| {
            if windows {
                "x64-windows-amg".to_owned()
            } else {
                "x64-linux".to_owned()
            }
        });
    let root = installed.join(&triplet);
    let lib = root.join("lib");
    let header = root.join("include/amg_tetwild/amg_tetwild.h");
    if !header.is_file() {
        fail(&format!(
            "fTetWild not found: {} is missing.\n\
             The `native` feature of amg-tetwild-sys (enabled by `amg-fem/tetwild`) needs the \
             vcpkg-built fTetWild (overlay port ports/ftetwild). From the repository root run\n  \
             vcpkg install --triplet {triplet}\n\
             (or `--x-install-root=<dir>` and set AMG_VCPKG_INSTALLED=<dir>), see docs/dev-setup.md.",
            header.display()
        ));
    }
    println!("cargo:rerun-if-changed={}", header.display());
    check_header(&header, &manifest.join("src/lib.rs"));

    println!("cargo:rustc-link-search=native={}", lib.display());
    // Not bundled into the rlib: amg_tetwild is ~300 MB; the final link finds it on the
    // search path, which cargo passes on to dependent crates.
    for name in ["amg_tetwild", "spdlog", "fmt"] {
        require(&lib, name, windows);
        println!("cargo:rustc-link-lib=static:-bundle={name}");
    }
    // oneTBB: the same static library amg-manifold-sys links (one TBB per process, ADR-003).
    let tbb = if windows { "tbb12" } else { "tbb" };
    require(&lib, tbb, windows);
    println!("cargo:rustc-link-lib=static:-bundle={tbb}");
    // MPIR: import library + DLL (LGPL-3.0, dynamic link, ADR-012).
    if windows {
        require(&lib, "mpir", true);
        println!("cargo:rustc-link-lib=dylib=mpir");
        copy_dll(&root.join("bin/mpir.dll"));
        // geogram (file system, clipboard, process privileges).
        for sys in ["shell32", "user32", "advapi32"] {
            println!("cargo:rustc-link-lib=dylib={sys}");
        }
    } else {
        println!("cargo:rustc-link-lib=dylib=gmp");
        println!("cargo:rustc-link-lib=dylib=stdc++");
        println!("cargo:rustc-link-lib=dylib=pthread");
    }
    if env::var_os("CARGO_FEATURE_TETGEN").is_some() {
        // TetGen (AGPL-3.0, ADR-012): vcpkg manifest feature `tetgen`.
        let tg_header = root.join("include/amg_tetgen/amg_tetgen.h");
        if !tg_header.is_file() {
            fail(&format!(
                "TetGen not found: {} is missing. The `tetgen` feature needs the vcpkg-built                  TetGen (overlay port ports/tetgen): vcpkg install --triplet {triplet}                  --x-feature=tetgen",
                tg_header.display()
            ));
        }
        println!("cargo:rerun-if-changed={}", tg_header.display());
        check_names(&tg_header, &manifest.join("src/tetgen.rs"), "amg_tg_");
        require(&lib, "amg_tetgen", windows);
        println!("cargo:rustc-link-lib=static:-bundle=amg_tetgen");
    }
    println!("cargo:include={}", root.join("include").display());
    println!("cargo:bin={}", root.join("bin").display());
}

fn lib_file(name: &str, windows: bool) -> String {
    if windows {
        format!("{name}.lib")
    } else {
        format!("lib{name}.a")
    }
}

fn require(lib: &Path, name: &str, windows: bool) {
    if !lib.join(lib_file(name, windows)).is_file() {
        fail(&format!("library {name} not found in {}", lib.display()));
    }
}

/// Copies the MPIR DLL into `target/<profile>` and its `deps/` and `examples/` folders.
fn copy_dll(dll: &Path) {
    if !dll.is_file() {
        fail(&format!("{} is missing (MPIR DLL)", dll.display()));
    }
    println!("cargo:rerun-if-changed={}", dll.display());
    let Some(out) = env::var_os("OUT_DIR").map(PathBuf::from) else {
        return;
    };
    // OUT_DIR = target/<profile>/build/<pkg>-<hash>/out
    let Some(profile_dir) = out.ancestors().nth(3) else {
        return;
    };
    let name = dll.file_name().unwrap_or_default();
    for dir in [
        profile_dir.to_path_buf(),
        profile_dir.join("deps"),
        profile_dir.join("examples"),
    ] {
        if fs::create_dir_all(&dir).is_err() {
            continue;
        }
        let dst = dir.join(name);
        let same = fs::metadata(&dst)
            .ok()
            .zip(fs::metadata(dll).ok())
            .is_some_and(|(a, b)| a.len() == b.len() && a.modified().ok() >= b.modified().ok());
        if !same && let Err(e) = fs::copy(dll, &dst) {
            // A running test may hold the old copy open; that copy is identical.
            println!(
                "cargo:warning=could not copy {} to {}: {e}",
                dll.display(),
                dst.display()
            );
        }
    }
}

/// Every `pub fn amg_ftw_*` declared in `lib.rs` must appear in the pinned header, and the
/// header's API version must match.
fn check_header(header: &Path, lib_rs: &Path) {
    check_names(header, lib_rs, "amg_ftw_");
    let h = fs::read_to_string(header).unwrap_or_default();
    if !h.contains(&format!("#define AMG_FTW_API_VERSION {API_VERSION}")) {
        fail(&format!(
            "{} has a different AMG_FTW_API_VERSION than amg-tetwild-sys ({API_VERSION}); \
             re-run vcpkg install or update the crate.",
            header.display()
        ));
    }
}

/// Every `pub fn <prefix>*` declared in `src` must appear in `header`.
fn check_names(header: &Path, src: &Path, prefix: &str) {
    let h = fs::read_to_string(header).unwrap_or_default();
    let src = fs::read_to_string(src).unwrap_or_default();
    let missing: Vec<&str> = src
        .lines()
        .filter_map(|l| l.trim().strip_prefix("pub fn "))
        .filter_map(|l| l.split('(').next())
        .filter(|name| name.starts_with(prefix))
        .filter(|name| !h.contains(&format!("{name}(")))
        .collect();
    if !missing.is_empty() {
        fail(&format!(
            "{} does not declare {} (port drift? Update the declarations.)",
            header.display(),
            missing.join(", ")
        ));
    }
}

fn fail(msg: &str) -> ! {
    eprintln!("error: {msg}");
    std::process::exit(1);
}
