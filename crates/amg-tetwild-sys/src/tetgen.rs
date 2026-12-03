//! FFI to TetGen 1.6 (Hang Si, AGPL-3.0, ADR-012) through the C API of `ports/tetgen`
//! (`amg_tetgen.h`), feature `tetgen`.
//!
//! TetGen is a constrained Delaunay mesher: boundary triangles may be split by Steiner points
//! but the boundary stays exactly on the input surface. It needs clean input (closed,
//! no self-intersections); it fails, rather than repairs, otherwise.

use std::ffi::{CStr, c_void};

use crate::{TetOutput, TetWildError};

/// Raw declarations of `amg_tetgen.h`.
#[allow(missing_docs, non_camel_case_types)]
pub mod ffi {
    use std::ffi::{c_char, c_int, c_void};

    /// `AMG_TG_API_VERSION`.
    pub const API_VERSION: i32 = 1;
    pub const AMG_TG_OK: i32 = 0;
    pub const AMG_TG_CANCELLED: i32 = 1;
    pub const AMG_TG_ERROR: i32 = 2;

    /// `amg_tg_params`.
    #[derive(Debug, Clone, Copy)]
    #[repr(C)]
    pub struct amg_tg_params {
        pub max_volume: f64,
        pub radius_edge: f64,
        pub min_dihedral: f64,
        pub preserve_surface: i32,
        pub verbose: i32,
    }

    /// Opaque `amg_tg_result`.
    #[derive(Debug)]
    #[repr(C)]
    pub struct amg_tg_result {
        _p: [u8; 0],
    }

    pub type amg_tg_cancel_fn = Option<unsafe extern "C" fn(user: *mut c_void) -> c_int>;

    unsafe extern "C" {
        pub fn amg_tg_default_params(out: *mut amg_tg_params);
        pub fn amg_tg_tetrahedralize(
            vertices: *const f64,
            nv: usize,
            faces: *const u32,
            nf: usize,
            params: *const amg_tg_params,
            cancel: amg_tg_cancel_fn,
            user: *mut c_void,
            out: *mut *mut amg_tg_result,
        ) -> i32;
        pub fn amg_tg_result_status(r: *const amg_tg_result) -> i32;
        pub fn amg_tg_result_error(r: *const amg_tg_result) -> *const c_char;
        pub fn amg_tg_result_vertex_count(r: *const amg_tg_result) -> usize;
        pub fn amg_tg_result_tet_count(r: *const amg_tg_result) -> usize;
        pub fn amg_tg_result_copy(r: *const amg_tg_result, vertices: *mut f64, tets: *mut u32);
        pub fn amg_tg_result_free(r: *mut amg_tg_result);
        pub fn amg_tg_version() -> *const c_char;
        pub fn amg_tg_api_version() -> i32;
    }
}

/// TetGen switches (`-pq<radius_edge>/<min_dihedral>a<max_volume>[Y]`).
#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    /// Largest tet volume (`-a`), `None` = no volume constraint.
    pub max_volume: Option<f64>,
    /// Largest radius-edge ratio (`-q`, default 1.5); `None` = no quality refinement.
    pub radius_edge: Option<f64>,
    /// Smallest dihedral angle, degrees (default 10).
    pub min_dihedral: f64,
    /// Keep the input boundary triangles (`-Y`).
    pub preserve_surface: bool,
    /// Print TetGen's log.
    pub verbose: bool,
}

impl Default for Params {
    fn default() -> Self {
        Params {
            max_volume: None,
            radius_edge: Some(1.5),
            min_dihedral: 10.0,
            preserve_surface: false,
            verbose: false,
        }
    }
}

/// `"TetGen 1.6.0 … amg1"` (mesh cache keys).
pub fn version() -> String {
    // SAFETY: returns a pointer to a static NUL-terminated string.
    let p = unsafe { ffi::amg_tg_version() };
    if p.is_null() {
        return String::new();
    }
    // SAFETY: non-null, static, NUL-terminated (amg_tetgen.cpp).
    unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned()
}

/// The C API version of the linked TetGen wrapper.
pub fn api_version() -> i32 {
    // SAFETY: no arguments, returns a constant.
    unsafe { ffi::amg_tg_api_version() }
}

unsafe extern "C" fn cancel_trampoline(user: *mut c_void) -> std::ffi::c_int {
    // SAFETY: `user` is the `&&dyn Fn` passed to `amg_tg_tetrahedralize`, alive for the call.
    let cancel = unsafe { &*(user as *const &(dyn Fn() -> bool + Sync)) };
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(cancel)).map_or(1, std::ffi::c_int::from)
}

/// Meshes one closed triangle surface into TET4 with TetGen. `cancel` is polled from TetGen's
/// main loops (every 64 iterations). Runs on a thread with a 64 MB stack; one call at a time
/// per process.
///
/// # Errors
/// [`TetWildError::Input`] for an index out of range, [`TetWildError::Cancelled`], or
/// [`TetWildError::Failed`] with TetGen's error (self-intersections, small features, ...).
pub fn tetrahedralize(
    vertices: &[[f64; 3]],
    faces: &[[u32; 3]],
    params: &Params,
    cancel: &(dyn Fn() -> bool + Sync),
) -> Result<TetOutput, TetWildError> {
    let nv = vertices.len();
    if let Some(bad) = faces.iter().flatten().find(|&&i| i as usize >= nv) {
        return Err(TetWildError::Input(format!(
            "face index {bad} out of range ({nv} vertices)"
        )));
    }
    if cancel() {
        return Err(TetWildError::Cancelled);
    }
    std::thread::scope(|s| {
        std::thread::Builder::new()
            .name("tetgen".to_owned())
            .stack_size(crate::NATIVE_STACK)
            .spawn_scoped(s, || native_call(vertices, faces, params, cancel))
            .map_err(|e| TetWildError::Failed(format!("cannot start the mesher thread: {e}")))?
            .join()
            .map_err(|_| TetWildError::Failed("mesher thread panicked".to_owned()))?
    })
}

fn native_call(
    vertices: &[[f64; 3]],
    faces: &[[u32; 3]],
    params: &Params,
    cancel: &(dyn Fn() -> bool + Sync),
) -> Result<TetOutput, TetWildError> {
    let mut p = std::mem::MaybeUninit::<ffi::amg_tg_params>::zeroed();
    // SAFETY: writes a full `amg_tg_params`.
    unsafe { ffi::amg_tg_default_params(p.as_mut_ptr()) };
    // SAFETY: initialised above (zeroed before, so every field is valid).
    let mut p = unsafe { p.assume_init() };
    p.max_volume = params.max_volume.unwrap_or(0.0);
    p.radius_edge = params.radius_edge.unwrap_or(0.0);
    p.min_dihedral = params.min_dihedral;
    p.preserve_surface = i32::from(params.preserve_surface);
    p.verbose = i32::from(params.verbose);
    let user: &(dyn Fn() -> bool + Sync) = cancel;
    let mut out: *mut ffi::amg_tg_result = std::ptr::null_mut();
    // SAFETY: arrays valid for nv / nf elements (`[T; 3]` is contiguous); `user` points to a
    // fat reference that outlives the call; `out` receives an owned result freed below.
    let status = unsafe {
        ffi::amg_tg_tetrahedralize(
            vertices.as_ptr().cast(),
            vertices.len(),
            faces.as_ptr().cast(),
            faces.len(),
            &p,
            Some(cancel_trampoline),
            std::ptr::from_ref(&user).cast_mut().cast(),
            &mut out,
        )
    };
    if out.is_null() {
        return Err(TetWildError::Failed("out of memory".to_owned()));
    }
    let result = Owned(out);
    match status {
        ffi::AMG_TG_OK => {
            // SAFETY: valid handle.
            let (nv, nt) = unsafe {
                (
                    ffi::amg_tg_result_vertex_count(result.0),
                    ffi::amg_tg_result_tet_count(result.0),
                )
            };
            let mut v = vec![[0.0_f64; 3]; nv];
            let mut t = vec![[0_u32; 4]; nt];
            // SAFETY: buffers hold exactly 3·nv doubles and 4·nt u32.
            unsafe {
                ffi::amg_tg_result_copy(result.0, v.as_mut_ptr().cast(), t.as_mut_ptr().cast());
            }
            Ok(TetOutput {
                vertices: v,
                tets: t,
            })
        }
        ffi::AMG_TG_CANCELLED => Err(TetWildError::Cancelled),
        _ => {
            // SAFETY: valid handle; the string lives until the handle is freed.
            let msg = unsafe { CStr::from_ptr(ffi::amg_tg_result_error(result.0)) }
                .to_string_lossy()
                .into_owned();
            Err(TetWildError::Failed(msg))
        }
    }
}

struct Owned(*mut ffi::amg_tg_result);

impl Drop for Owned {
    fn drop(&mut self) {
        // SAFETY: the handle came from `amg_tg_tetrahedralize` and is freed once.
        unsafe { ffi::amg_tg_result_free(self.0) };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn meshes_a_cube_and_cancels() {
        assert_eq!(api_version(), ffi::API_VERSION);
        assert!(version().starts_with("TetGen 1.6"));
        let (v, f) = cube();
        let p = Params {
            max_volume: Some(1.0),
            ..Params::default()
        };
        let out = tetrahedralize(&v, &f, &p, &|| false).unwrap();
        assert!(out.tets.len() > 500, "{}", out.tets.len());
        // Boundary kept exactly: every vertex lies in the cube.
        assert!(
            out.vertices
                .iter()
                .flatten()
                .all(|&c| (-1e-9..=10.0 + 1e-9).contains(&c))
        );
        assert_eq!(
            tetrahedralize(&v, &f, &p, &|| true),
            Err(TetWildError::Cancelled)
        );
        let calls = std::sync::atomic::AtomicU32::new(0);
        let p = Params {
            max_volume: Some(0.001),
            ..Params::default()
        };
        let r = tetrahedralize(&v, &f, &p, &|| {
            calls.fetch_add(1, std::sync::atomic::Ordering::Relaxed) > 3
        });
        assert_eq!(r, Err(TetWildError::Cancelled));
    }

    #[test]
    fn self_intersecting_input_fails_cleanly() {
        let (mut v, f) = cube();
        // Push one corner through the opposite face.
        v[7] = [-5.0, -5.0, -5.0];
        let r = tetrahedralize(&v, &f, &Params::default(), &|| false);
        assert!(matches!(r, Err(TetWildError::Failed(_))), "{r:?}");
    }
}
