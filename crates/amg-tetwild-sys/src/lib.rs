//! FFI to fTetWild (Hu et al., SIGGRAPH 2020, MPL-2.0) through the small C API of the
//! `ports/ftetwild` vcpkg overlay port (`amg_tetwild.h`), plus a safe layer that
//! `amg-fem::mesh` uses (S13 FEM-02, ADR-008).
//!
//! This is the documented FFI boundary: all `unsafe` for tet meshing lives in this crate.
//!
//! - [`ffi`] holds hand-written declarations of `amg_tetwild.h`. `build.rs` checks every name
//!   and the API version against the installed header.
//! - [`tetrahedralize`] meshes one triangle surface into TET4 in-process (fTetWild's library
//!   API `floatTetWild::tetrahedralization`, no CLI and no files). It runs the native call on a
//!   thread with a 64 MB stack (fTetWild's CLI sets the same for its TBB workers), forwards
//!   cancellation and progress callbacks, and copies the result into Rust memory.
//!
//! The C side serialises calls (fTetWild keeps a global logger and statistics), never lets a
//! C++ exception escape, and turns geogram assertions into errors instead of aborting.
//!
//! Results are reproducible (C API version 2, S13 FEM-27): the same input and [`Params`] give a
//! bit-identical mesh whatever [`Params::threads`], the machine load and what the process meshed
//! before. Upstream fTetWild and geogram seed shuffles from `std::random_device`, keep
//! process-wide generators and collect some TBB results in scheduling order; the port's
//! `amg-deterministic.patch` and `geogram-deterministic.patch` fix all three.
//!
//! Without the `native` feature nothing is linked and [`available`] is `false`;
//! [`tetrahedralize`] then returns [`TetWildError::Unavailable`].
//!
//! With the `tetgen` feature the crate also links TetGen 1.6 (AGPL-3.0, ADR-012; vcpkg port
//! `ports/tetgen`) and exposes it as `tetgen::tetrahedralize` (same safe-layer shape).

#![allow(unsafe_code)]

use std::ffi::{CStr, c_void};

#[cfg(feature = "tetgen")]
pub mod tetgen;

/// Raw declarations of `amg_tetwild.h` (API version [`ffi::API_VERSION`]).
#[allow(missing_docs, non_camel_case_types)]
pub mod ffi {
    use std::ffi::{c_char, c_int, c_void};

    /// `AMG_FTW_API_VERSION` (2 since FEM-27: reproducible results, same declarations).
    pub const API_VERSION: i32 = 2;
    pub const AMG_FTW_OK: i32 = 0;
    pub const AMG_FTW_CANCELLED: i32 = 1;
    pub const AMG_FTW_ERROR: i32 = 2;

    /// `amg_ftw_params`.
    #[derive(Debug, Clone, Copy)]
    #[repr(C)]
    pub struct amg_ftw_params {
        pub edge_length_abs: f64,
        pub edge_length_rel: f64,
        pub eps_rel: f64,
        pub max_its: i32,
        pub stop_energy: f64,
        pub num_threads: i32,
        pub verbose: i32,
        pub bg_vertices: *const f64,
        pub bg_nv: usize,
        pub bg_tets: *const u32,
        pub bg_nt: usize,
        pub bg_values: *const f64,
    }

    /// Opaque `amg_ftw_result`.
    #[derive(Debug)]
    #[repr(C)]
    pub struct amg_ftw_result {
        _p: [u8; 0],
    }

    pub type amg_ftw_cancel_fn = Option<unsafe extern "C" fn(user: *mut c_void) -> c_int>;
    pub type amg_ftw_progress_fn =
        Option<unsafe extern "C" fn(user: *mut c_void, stage: i32, fraction: f64)>;

    unsafe extern "C" {
        pub fn amg_ftw_default_params(out: *mut amg_ftw_params);
        pub fn amg_ftw_tetrahedralize(
            vertices: *const f64,
            nv: usize,
            faces: *const u32,
            nf: usize,
            params: *const amg_ftw_params,
            cancel: amg_ftw_cancel_fn,
            progress: amg_ftw_progress_fn,
            user: *mut c_void,
            out: *mut *mut amg_ftw_result,
        ) -> i32;
        pub fn amg_ftw_result_status(r: *const amg_ftw_result) -> i32;
        pub fn amg_ftw_result_error(r: *const amg_ftw_result) -> *const c_char;
        pub fn amg_ftw_result_vertex_count(r: *const amg_ftw_result) -> usize;
        pub fn amg_ftw_result_tet_count(r: *const amg_ftw_result) -> usize;
        pub fn amg_ftw_result_copy(r: *const amg_ftw_result, vertices: *mut f64, tets: *mut u32);
        pub fn amg_ftw_result_free(r: *mut amg_ftw_result);
        pub fn amg_ftw_version() -> *const c_char;
        pub fn amg_ftw_api_version() -> i32;
    }
}

/// True when the native library is linked (feature `native`).
pub const fn available() -> bool {
    cfg!(feature = "native")
}

/// Meshing parameters (fTetWild's command-line options, as far as Amalgam uses them).
#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    /// Target edge length, absolute (same unit as the input; fTetWild `-l` scaled). `None`:
    /// [`Params::edge_length_rel`].
    pub edge_length_abs: Option<f64>,
    /// Target edge length relative to the bounding-box diagonal (fTetWild default 0.05).
    pub edge_length_rel: f64,
    /// Envelope relative to the bounding-box diagonal (fTetWild `-e`, default 1e-3).
    pub eps_rel: f64,
    /// Optimisation iterations (default 80).
    pub max_its: u32,
    /// Stop energy (default 10).
    pub stop_energy: f64,
    /// TBB threads; 0 = all hardware threads. Changes the speed, never the result (FEM-27).
    pub threads: u32,
    /// Keep fTetWild's console log.
    pub verbose: bool,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            edge_length_abs: None,
            edge_length_rel: 0.05,
            eps_rel: 1e-3,
            max_its: 80,
            stop_energy: 10.0,
            threads: 0,
            verbose: false,
        }
    }
}

/// Optional background sizing mesh (fTetWild `--bg-mesh`, in-process): a tet mesh and one
/// target edge length per vertex.
#[derive(Clone, Copy, Debug, Default)]
pub struct BackgroundMesh<'a> {
    /// Vertices.
    pub vertices: &'a [[f64; 3]],
    /// Tets (vertex indices).
    pub tets: &'a [[u32; 4]],
    /// Target edge length per vertex.
    pub values: &'a [f64],
}

/// One TET4 mesh as fTetWild returns it (orientation as fTetWild writes it; unreferenced
/// vertices possible).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TetOutput {
    /// Vertex positions.
    pub vertices: Vec<[f64; 3]>,
    /// Tets, 4 vertex indices each.
    pub tets: Vec<[u32; 4]>,
}

/// Errors of [`tetrahedralize`].
#[derive(Clone, Debug, PartialEq, Eq, thiserror::Error)]
pub enum TetWildError {
    /// The native library is not linked (feature `native` off).
    #[error("fTetWild is not built in")]
    Unavailable,
    /// The cancel callback asked to stop.
    #[error("cancelled")]
    Cancelled,
    /// fTetWild failed (message from the C side: an exception text or a status).
    #[error("fTetWild failed: {0}")]
    Failed(String),
    /// Bad input (index out of range, background mesh of the wrong size).
    #[error("bad input: {0}")]
    Input(String),
}

/// Library version, e.g. `"fTetWild 8118f81… amg1"` (goes into mesh cache keys).
pub fn version() -> String {
    #[cfg(feature = "native")]
    {
        // SAFETY: returns a pointer to a static NUL-terminated string.
        let p = unsafe { ffi::amg_ftw_version() };
        if p.is_null() {
            return String::new();
        }
        // SAFETY: non-null, static, NUL-terminated (amg_tetwild.cpp).
        unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned()
    }
    #[cfg(not(feature = "native"))]
    {
        String::new()
    }
}

/// The C API version of the linked library (`None` without `native`).
pub fn api_version() -> Option<i32> {
    #[cfg(feature = "native")]
    {
        // SAFETY: no arguments, returns a constant.
        Some(unsafe { ffi::amg_ftw_api_version() })
    }
    #[cfg(not(feature = "native"))]
    {
        None
    }
}

/// Callbacks shared with the native threads.
struct Callbacks<'a> {
    cancel: &'a (dyn Fn() -> bool + Sync),
    progress: &'a (dyn Fn(u32, f64) + Sync),
}

#[cfg_attr(not(feature = "native"), allow(dead_code))]
unsafe extern "C" fn cancel_trampoline(user: *mut c_void) -> std::ffi::c_int {
    // SAFETY: `user` is the `&Callbacks` passed to `amg_ftw_tetrahedralize`, alive for the
    // whole call (the C side clears the callbacks before returning).
    let cb = unsafe { &*(user as *const Callbacks<'_>) };
    // A panic must not unwind into C++.
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| (cb.cancel)()))
        .map_or(1, std::ffi::c_int::from)
}

#[cfg_attr(not(feature = "native"), allow(dead_code))]
unsafe extern "C" fn progress_trampoline(user: *mut c_void, stage: i32, fraction: f64) {
    // SAFETY: as in `cancel_trampoline`.
    let cb = unsafe { &*(user as *const Callbacks<'_>) };
    let stage = u32::try_from(stage).unwrap_or(0);
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        (cb.progress)(stage, fraction.clamp(0.0, 1.0));
    }));
}

/// Stack size of the thread that runs the native call (fTetWild's CLI uses 64 MB for TBB
/// workers; its main thread recurses as deep).
pub const NATIVE_STACK: usize = 64 * 1024 * 1024;

/// Meshes one triangle surface (`vertices`, `faces` with indices into `vertices`) into TET4.
///
/// `cancel` and `progress` are called from fTetWild's threads (TBB workers included) while the
/// call runs; `cancel` returning `true` stops it at the next check (fTetWild's loops check
/// every 64 iterations) and the call returns [`TetWildError::Cancelled`]. `progress(stage,
/// fraction)`: stage 1 simplify, 2 Delaunay, 3 triangle insertion, 4 optimisation, 5 interior
/// extraction.
///
/// Blocks the calling thread; one call runs at a time per process (others wait). The output is
/// a function of `vertices`, `faces`, `params` (thread count aside) and `background` only
/// (crate docs, FEM-27).
///
/// # Errors
/// [`TetWildError::Unavailable`] without the `native` feature, [`TetWildError::Input`] for an
/// index out of range, [`TetWildError::Cancelled`], or [`TetWildError::Failed`] with fTetWild's
/// message.
pub fn tetrahedralize(
    vertices: &[[f64; 3]],
    faces: &[[u32; 3]],
    params: &Params,
    background: Option<BackgroundMesh<'_>>,
    cancel: &(dyn Fn() -> bool + Sync),
    progress: &(dyn Fn(u32, f64) + Sync),
) -> Result<TetOutput, TetWildError> {
    let nv = vertices.len();
    if let Some(bad) = faces.iter().flatten().find(|&&i| i as usize >= nv) {
        return Err(TetWildError::Input(format!(
            "face index {bad} out of range ({nv} vertices)"
        )));
    }
    if let Some(bg) = background {
        if bg.values.len() != bg.vertices.len() {
            return Err(TetWildError::Input(
                "background mesh: one value per vertex".to_owned(),
            ));
        }
        if bg
            .tets
            .iter()
            .flatten()
            .any(|&i| i as usize >= bg.vertices.len())
        {
            return Err(TetWildError::Input(
                "background mesh: tet index out of range".to_owned(),
            ));
        }
    }
    if !available() {
        return Err(TetWildError::Unavailable);
    }
    if cancel() {
        return Err(TetWildError::Cancelled);
    }
    let cb = Callbacks { cancel, progress };
    std::thread::scope(|s| {
        std::thread::Builder::new()
            .name("ftetwild".to_owned())
            .stack_size(NATIVE_STACK)
            .spawn_scoped(s, || native_call(vertices, faces, params, background, &cb))
            .map_err(|e| TetWildError::Failed(format!("cannot start the mesher thread: {e}")))?
            .join()
            .map_err(|_| TetWildError::Failed("mesher thread panicked".to_owned()))?
    })
}

#[cfg(feature = "native")]
fn native_call(
    vertices: &[[f64; 3]],
    faces: &[[u32; 3]],
    params: &Params,
    background: Option<BackgroundMesh<'_>>,
    cb: &Callbacks<'_>,
) -> Result<TetOutput, TetWildError> {
    let mut p = std::mem::MaybeUninit::<ffi::amg_ftw_params>::zeroed();
    // SAFETY: writes a full `amg_ftw_params` into `p`.
    unsafe { ffi::amg_ftw_default_params(p.as_mut_ptr()) };
    // SAFETY: initialised above (and zeroed before, so every field is valid).
    let mut p = unsafe { p.assume_init() };
    p.edge_length_abs = params.edge_length_abs.unwrap_or(0.0);
    p.edge_length_rel = params.edge_length_rel;
    p.eps_rel = params.eps_rel;
    p.max_its = i32::try_from(params.max_its).unwrap_or(i32::MAX);
    p.stop_energy = params.stop_energy;
    p.num_threads = i32::try_from(params.threads).unwrap_or(0);
    p.verbose = i32::from(params.verbose);
    if let Some(bg) = background {
        p.bg_vertices = bg.vertices.as_ptr().cast();
        p.bg_nv = bg.vertices.len();
        p.bg_tets = bg.tets.as_ptr().cast();
        p.bg_nt = bg.tets.len();
        p.bg_values = bg.values.as_ptr();
    }
    let mut out: *mut ffi::amg_ftw_result = std::ptr::null_mut();
    // SAFETY: the arrays are valid for `nv`/`nf` elements of 3 doubles / 3 u32 (`[T; 3]` is
    // contiguous), the background arrays (if any) for their lengths; `cb` outlives the call and
    // the trampolines only read it; `out` receives an owned result freed below.
    let status = unsafe {
        ffi::amg_ftw_tetrahedralize(
            vertices.as_ptr().cast(),
            vertices.len(),
            faces.as_ptr().cast(),
            faces.len(),
            &p,
            Some(cancel_trampoline),
            Some(progress_trampoline),
            std::ptr::from_ref(cb).cast_mut().cast(),
            &mut out,
        )
    };
    if out.is_null() {
        return Err(TetWildError::Failed("out of memory".to_owned()));
    }
    let result = Owned(out);
    match status {
        ffi::AMG_FTW_OK => {
            // SAFETY: `result` is a valid result handle.
            let (nv, nt) = unsafe {
                (
                    ffi::amg_ftw_result_vertex_count(result.0),
                    ffi::amg_ftw_result_tet_count(result.0),
                )
            };
            let mut v = vec![[0.0_f64; 3]; nv];
            let mut t = vec![[0_u32; 4]; nt];
            // SAFETY: the buffers hold exactly 3·nv doubles and 4·nt u32.
            unsafe {
                ffi::amg_ftw_result_copy(result.0, v.as_mut_ptr().cast(), t.as_mut_ptr().cast());
            }
            Ok(TetOutput {
                vertices: v,
                tets: t,
            })
        }
        ffi::AMG_FTW_CANCELLED => Err(TetWildError::Cancelled),
        _ => {
            // SAFETY: valid handle; the string lives until the handle is freed.
            let msg = unsafe { CStr::from_ptr(ffi::amg_ftw_result_error(result.0)) }
                .to_string_lossy()
                .into_owned();
            Err(TetWildError::Failed(msg))
        }
    }
}

#[cfg(not(feature = "native"))]
fn native_call(
    _vertices: &[[f64; 3]],
    _faces: &[[u32; 3]],
    _params: &Params,
    _background: Option<BackgroundMesh<'_>>,
    _cb: &Callbacks<'_>,
) -> Result<TetOutput, TetWildError> {
    Err(TetWildError::Unavailable)
}

/// Owns an `amg_ftw_result`.
#[cfg_attr(not(feature = "native"), allow(dead_code))]
struct Owned(*mut ffi::amg_ftw_result);

impl Drop for Owned {
    fn drop(&mut self) {
        #[cfg(feature = "native")]
        // SAFETY: the handle came from `amg_ftw_tetrahedralize` and is freed once.
        unsafe {
            ffi::amg_ftw_result_free(self.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_bad_indices_before_the_native_call() {
        let v = [[0.0; 3]; 3];
        let err = tetrahedralize(
            &v,
            &[[0, 1, 3]],
            &Params::default(),
            None,
            &|| false,
            &|_, _| {},
        )
        .unwrap_err();
        assert!(matches!(err, TetWildError::Input(_)), "{err}");
    }

    #[cfg(not(feature = "native"))]
    #[test]
    fn unavailable_without_native() {
        assert!(!available());
        let v = [[0.0; 3]; 3];
        let err = tetrahedralize(
            &v,
            &[[0, 1, 2]],
            &Params::default(),
            None,
            &|| false,
            &|_, _| {},
        )
        .unwrap_err();
        assert_eq!(err, TetWildError::Unavailable);
    }

    #[cfg(feature = "native")]
    mod native {
        use super::*;
        use std::sync::atomic::{AtomicU32, Ordering};

        /// Closed cube [0, 10]³, 12 triangles, outward.
        fn cube() -> (Vec<[f64; 3]>, Vec<[u32; 3]>) {
            let v = (0..8)
                .map(|i| {
                    [
                        f64::from(i & 1) * 10.0,
                        f64::from((i >> 1) & 1) * 10.0,
                        f64::from((i >> 2) & 1) * 10.0,
                    ]
                })
                .collect();
            let f = vec![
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
            ];
            (v, f)
        }

        fn signed_volume(o: &TetOutput) -> f64 {
            o.tets
                .iter()
                .map(|t| {
                    let p = t.map(|i| o.vertices[i as usize]);
                    let a = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
                    let b = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
                    let c = [p[3][0] - p[0][0], p[3][1] - p[0][1], p[3][2] - p[0][2]];
                    (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                        + a[2] * (b[0] * c[1] - b[1] * c[0]))
                        / 6.0
                })
                .sum()
        }

        #[test]
        fn meshes_a_cube() {
            assert_eq!(api_version(), Some(ffi::API_VERSION));
            assert!(version().starts_with("fTetWild "), "{}", version());
            let (v, f) = cube();
            let stages = AtomicU32::new(0);
            let p = Params {
                edge_length_abs: Some(2.0),
                ..Params::default()
            };
            let out = tetrahedralize(&v, &f, &p, None, &|| false, &|s, _| {
                stages.fetch_or(1 << s, Ordering::Relaxed);
            })
            .unwrap();
            assert!(out.tets.len() > 100, "{} tets", out.tets.len());
            let vol = signed_volume(&out).abs();
            assert!((vol - 1000.0).abs() < 1.0, "volume {vol}");
            // fTetWild's debug outputs are off: nothing lands in the working directory
            // (upstream wrote `_tracked_surface.stl` there on every call).
            assert!(!std::path::Path::new("__tracked_surface.stl").exists());
            assert_eq!(stages.load(Ordering::Relaxed) & 0b11_1110, 0b11_1110);
        }

        #[test]
        fn cancel_before_and_during() {
            let (v, f) = cube();
            let p = Params {
                edge_length_abs: Some(0.5),
                ..Params::default()
            };
            assert_eq!(
                tetrahedralize(&v, &f, &p, None, &|| true, &|_, _| {}),
                Err(TetWildError::Cancelled)
            );
            let calls = AtomicU32::new(0);
            let r = tetrahedralize(
                &v,
                &f,
                &p,
                None,
                &|| calls.fetch_add(1, Ordering::Relaxed) > 20,
                &|_, _| {},
            );
            assert_eq!(r, Err(TetWildError::Cancelled));
            // The library is usable again after a cancelled call.
            let p = Params {
                edge_length_abs: Some(3.0),
                ..Params::default()
            };
            assert!(tetrahedralize(&v, &f, &p, None, &|| false, &|_, _| {}).is_ok());
        }

        /// FEM-27: the same input gives a bit-identical mesh at 0 (all), 1 and 3 threads, while
        /// every core is busy, and after another body was meshed in between (fTetWild and
        /// geogram generators restart per call; upstream seeded shuffles from random_device).
        #[test]
        fn results_are_reproducible() {
            use std::sync::atomic::AtomicBool;
            assert!(version().ends_with(" amg2"), "{}", version());
            let (v, f) = cube();
            // A cube with a slanted top: no cospherical symmetry to hide order effects.
            let v: Vec<[f64; 3]> = v
                .into_iter()
                .map(|p| [p[0], p[1], p[2] * (1.0 + 0.03 * p[0] + 0.02 * p[1])])
                .collect();
            let p = |threads| Params {
                edge_length_abs: Some(1.2),
                threads,
                ..Params::default()
            };
            let run =
                |threads| tetrahedralize(&v, &f, &p(threads), None, &|| false, &|_, _| {}).unwrap();
            let stop = AtomicBool::new(false);
            let n = std::thread::available_parallelism().map_or(4, |n| n.get());
            std::thread::scope(|s| {
                for _ in 0..n {
                    s.spawn(|| {
                        let mut x = 1u64;
                        while !stop.load(Ordering::Relaxed) {
                            x = std::hint::black_box(x.wrapping_mul(31).wrapping_add(7));
                        }
                    });
                }
                let first = run(0);
                assert!(first.tets.len() > 500, "{} tets", first.tets.len());
                // Something else in between: the process-wide generators advance.
                let (cv, cf) = cube();
                let _ = tetrahedralize(&cv, &cf, &p(0), None, &|| false, &|_, _| {}).unwrap();
                for threads in [1, 3, 0] {
                    assert_eq!(run(threads), first, "threads {threads}");
                }
                stop.store(true, Ordering::Relaxed);
            });
        }

        #[test]
        fn empty_input_is_an_error_not_a_crash() {
            let r = tetrahedralize(&[], &[], &Params::default(), None, &|| false, &|_, _| {});
            assert!(matches!(r, Err(TetWildError::Failed(_))), "{r:?}");
        }
    }
}
