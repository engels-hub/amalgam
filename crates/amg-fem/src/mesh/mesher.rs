//! Tet meshers (note §4.1): the [`TetMesher`] trait, the fTetWild backend, backend choice
//! ([`mesher`]) and the meshing entry point [`tet_mesh`].

use std::sync::OnceLock;

use amg_core::Point3;
use amg_jobs::JobCtx;

use super::{MeshSettings, MesherChoice, SizeField, SurfaceBody, SurfaceInput, TetMesh};
use crate::{BodyIx, FemError};

/// A tet mesher backend. Produces TET4 with every element positively oriented as the backend
/// returned it (inverted ones are counted by `TetMesh::quality`, never "fixed"), the boundary
/// extracted and patches unassigned; [`transfer_patches`](super::transfer_patches) tags it.
pub trait TetMesher: Send + Sync {
    /// Backend name (`"fTetWild"`, `"TetGen"`).
    fn name(&self) -> &'static str;
    /// Backend version, part of the mesh cache key.
    fn version(&self) -> &'static str;
    /// Meshes every body of `input` with the sizes of `size`. Bodies are meshed separately and
    /// do not share nodes. Cancellable through `ctx`; reports progress.
    ///
    /// # Errors
    /// [`FemError::Mesher`] when the backend fails on a body, [`FemError::Cancelled`].
    fn mesh(
        &self,
        input: &SurfaceInput,
        size: &SizeField,
        ctx: &JobCtx,
    ) -> Result<TetMesh, FemError>;
}

/// The backend for `choice` (QUESTIONS #71): `Auto` is TetGen when the `tetgen` feature is on
/// and every body is clean (closed, manifold, oriented, no degenerate or self-intersecting
/// triangles), fTetWild otherwise.
///
/// # Errors
/// [`FemError::MesherUnavailable`] when the chosen backend is not compiled in.
pub fn mesher(choice: MesherChoice, input: &SurfaceInput) -> Result<Box<dyn TetMesher>, FemError> {
    match choice {
        MesherChoice::FTetWild => ftetwild(),
        MesherChoice::TetGen => tetgen(),
        MesherChoice::Auto => {
            if cfg!(feature = "tetgen") && input.bodies.iter().all(is_clean) {
                tetgen()
            } else {
                ftetwild()
            }
        }
    }
}

fn ftetwild() -> Result<Box<dyn TetMesher>, FemError> {
    if FTetWild::available() {
        Ok(Box::new(FTetWild::default()))
    } else {
        Err(FemError::MesherUnavailable("fTetWild"))
    }
}

fn tetgen() -> Result<Box<dyn TetMesher>, FemError> {
    #[cfg(feature = "tetgen")]
    {
        Ok(Box::new(super::tetgen::TetGen::default()))
    }
    #[cfg(not(feature = "tetgen"))]
    {
        Err(FemError::MesherUnavailable("TetGen"))
    }
}

/// Whether TetGen can take `body` as is: watertight (closed, manifold, consistently oriented),
/// one or more shells with positive volume, and no degenerate, duplicate or self-intersecting
/// triangles (S07 `AnalysisReport`).
pub fn is_clean(body: &SurfaceBody) -> bool {
    let Ok(m) = amg_mesh::IndexedMesh::new(body.positions.clone(), body.tris.clone()) else {
        return false;
    };
    let opts = amg_mesh::AnalyzeOpts {
        self_intersections: true,
        ..amg_mesh::AnalyzeOpts::default()
    };
    let Ok(r) = amg_mesh::analyze(&m, &opts, &JobCtx::detached()) else {
        return false;
    };
    r.is_watertight()
        && !r.is_inverted
        && r.degenerate_faces.is_empty()
        && r.duplicate_faces.is_empty()
        && r.self_intersecting_pairs
            .as_ref()
            .is_some_and(Vec::is_empty)
}

/// Meshes `input` with `settings` (global size, backend choice) and tags the boundary: size
/// field, [`mesher`], [`TetMesher::mesh`], [`transfer_patches`](super::transfer_patches).
/// With `MesherChoice::Auto`, a TetGen failure on clean input falls back to fTetWild.
///
/// Progress: meshing 0–90 %, tagging 90–100 %.
///
/// # Errors
/// As [`SizeField::build`], [`mesher`], [`TetMesher::mesh`] and `transfer_patches`.
pub fn tet_mesh(
    input: &SurfaceInput,
    settings: &MeshSettings,
    ctx: &JobCtx,
) -> Result<TetMesh, FemError> {
    let size = SizeField::build(input, settings)?;
    let backend = mesher(settings.mesher, input)?;
    let meshing = ctx.sub(0.0, 0.9);
    let mut m = match backend.mesh(input, &size, &meshing) {
        Err(FemError::Mesher { .. })
            if settings.mesher == MesherChoice::Auto && backend.name() != FTetWild::NAME =>
        {
            ftetwild()?.mesh(input, &size, &meshing)?
        }
        r => r?,
    };
    super::transfer_patches(&mut m, input, &ctx.sub(0.9, 1.0))?;
    Ok(m)
}

/// fTetWild (Hu et al. 2020, MPL-2.0) through `amg-tetwild-sys`, in-process.
///
/// Per body: target edge length = the global size; envelope
/// ε = min(1e-3 · body diagonal, 0.1 · smallest size) = at most 0.02 · global size (note §4.2,
/// FEM-02 measurement: 0.05 · smallest size made the 120k-tet case take 39 s, 0.1 · 24 s). The
/// boundary lies within ε of the input, so `TetMesh::envelope` = the largest ε used.
///
/// Reproducible (FEM-27): the same input and sizes give a bit-identical mesh whatever the thread
/// count, the machine load and what was meshed before (`amg-tetwild-sys` API version 2), so
/// [`TetMesh::content_hash`] is stable for an unchanged study.
#[derive(Clone, Debug, Default)]
pub struct FTetWild {
    /// Optional overrides (tests, benchmarks): TBB threads (0 = all hardware threads, the
    /// default and the user-facing setting); changes the speed, never the mesh.
    pub threads: u32,
    /// fTetWild's optimisation iterations (0 = its default, 80).
    pub max_its: u32,
}

impl FTetWild {
    /// Backend name.
    pub const NAME: &'static str = "fTetWild";

    /// True when `amg-tetwild-sys` is linked (feature `tetwild`).
    pub fn available() -> bool {
        cfg!(feature = "tetwild")
    }

    /// Envelope (absolute, mm) for a body of bounding-box diagonal `diag`.
    pub fn envelope_for(diag: f64, size: &SizeField) -> f64 {
        (1e-3 * diag).min(0.1 * size.min_size())
    }
}

impl TetMesher for FTetWild {
    fn name(&self) -> &'static str {
        Self::NAME
    }

    fn version(&self) -> &'static str {
        static V: OnceLock<String> = OnceLock::new();
        V.get_or_init(|| {
            #[cfg(feature = "tetwild")]
            {
                amg_tetwild_sys::version()
            }
            #[cfg(not(feature = "tetwild"))]
            {
                String::new()
            }
        })
    }

    fn mesh(
        &self,
        input: &SurfaceInput,
        size: &SizeField,
        ctx: &JobCtx,
    ) -> Result<TetMesh, FemError> {
        #[cfg(not(feature = "tetwild"))]
        {
            let _ = (input, size, ctx);
            Err(FemError::MesherUnavailable(Self::NAME))
        }
        #[cfg(feature = "tetwild")]
        {
            let weights: Vec<f64> = input
                .bodies
                .iter()
                .map(|b| b.tris.len().max(1) as f64)
                .collect();
            let total: f64 = weights.iter().sum::<f64>().max(1.0);
            let mut acc = MeshAccumulator::default();
            let mut start = 0.0;
            for (b, w) in input.bodies.iter().zip(&weights) {
                ctx.checkpoint()?;
                let end = start + w / total;
                let sub = ctx.sub(start as f32, end as f32);
                start = end;
                let diag = amg_core::Aabb3::from_points(b.positions.iter().copied()).diagonal();
                let eps = Self::envelope_for(diag, size);
                let params = amg_tetwild_sys::Params {
                    edge_length_abs: Some(size.global()),
                    eps_rel: if diag > 0.0 { eps / diag } else { 1e-3 },
                    threads: self.threads,
                    max_its: if self.max_its > 0 { self.max_its } else { 80 },
                    ..amg_tetwild_sys::Params::default()
                };
                let vertices: Vec<[f64; 3]> = b.positions.iter().map(|p| p.to_array()).collect();
                // Stage weights of fTetWild's five steps (measured on the corpus: optimisation
                // dominates).
                const STAGE: [(f32, f32); 6] = [
                    (0.0, 0.0),
                    (0.0, 0.05),
                    (0.05, 0.1),
                    (0.1, 0.3),
                    (0.3, 0.95),
                    (0.95, 1.0),
                ];
                let progress = |stage: u32, f: f64| {
                    let (lo, hi) = STAGE[(stage as usize).min(5)];
                    sub.progress(lo + (hi - lo) * f as f32);
                };
                let out = amg_tetwild_sys::tetrahedralize(
                    &vertices,
                    &b.tris,
                    &params,
                    None,
                    &|| sub.is_cancelled(),
                    &progress,
                )
                .map_err(|e| match e {
                    amg_tetwild_sys::TetWildError::Cancelled => FemError::Cancelled,
                    other => FemError::Mesher {
                        mesher: Self::NAME,
                        reason: format!("body {}: {other}", b.body.0),
                    },
                })?;
                if out.tets.is_empty() {
                    return Err(FemError::Mesher {
                        mesher: Self::NAME,
                        reason: format!("body {}: no tets (open or empty surface?)", b.body.0),
                    });
                }
                acc.push_body(b.body, &out.vertices, &out.tets, eps);
            }
            Ok(acc.finish())
        }
    }
}

/// Collects per-body meshes into one [`TetMesh`].
#[derive(Default)]
#[cfg_attr(
    not(any(feature = "tetwild", feature = "tetgen")),
    allow(dead_code, reason = "used by the mesher backends only")
)]
pub(crate) struct MeshAccumulator {
    nodes: Vec<Point3>,
    elems: Vec<[u32; 4]>,
    elem_body: Vec<BodyIx>,
    envelope: f64,
}

#[cfg_attr(
    not(any(feature = "tetwild", feature = "tetgen")),
    allow(dead_code, reason = "used by the mesher backends only")
)]
impl MeshAccumulator {
    /// Appends one body's mesh: drops unreferenced vertices and orients the whole body
    /// consistently (if most tets have negative volume, the backend's convention is the
    /// opposite one and every tet of the body is flipped; single tets are never flipped, so
    /// inverted elements stay visible to the quality report).
    pub(crate) fn push_body(
        &mut self,
        body: BodyIx,
        vertices: &[[f64; 3]],
        tets: &[[u32; 4]],
        envelope: f64,
    ) {
        let mut remap = vec![u32::MAX; vertices.len()];
        let base = self.nodes.len();
        let mut local: Vec<[u32; 4]> = Vec::with_capacity(tets.len());
        for t in tets {
            let mut out = [0u32; 4];
            for (k, &v) in t.iter().enumerate() {
                let slot = &mut remap[v as usize];
                if *slot == u32::MAX {
                    *slot = (self.nodes.len() - base) as u32;
                    self.nodes.push(Point3::from_array(vertices[v as usize]));
                }
                out[k] = *slot + base as u32;
            }
            local.push(out);
        }
        let negative = local
            .iter()
            .filter(|t| super::tet::tet_volume(&t.map(|n| self.nodes[n as usize])) < 0.0)
            .count();
        if 2 * negative > local.len() {
            for t in &mut local {
                t.swap(1, 2);
            }
        }
        self.elem_body
            .extend(std::iter::repeat_n(body, local.len()));
        self.elems.extend(local);
        self.envelope = self.envelope.max(envelope);
    }

    pub(crate) fn finish(self) -> TetMesh {
        TetMesh::from_tet4(self.nodes, self.elems, self.elem_body, self.envelope)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// FEM-27 Done-when 2: the determinism fix is not a thread setting. User-facing meshing
    /// (`tet_mesh` → `mesher` → `FTetWild::default()`) keeps all hardware threads (0), and so
    /// does the FFI default.
    #[test]
    fn user_facing_ftetwild_uses_all_hardware_threads() {
        assert_eq!(FTetWild::default().threads, 0);
        #[cfg(feature = "tetwild")]
        assert_eq!(amg_tetwild_sys::Params::default().threads, 0);
    }
}
