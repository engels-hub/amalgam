//! TetGen backend (cargo feature `tetgen`; TetGen 1.6, AGPL-3.0, ADR-008 / ADR-012).
//!
//! Constrained Delaunay: the boundary stays exactly on the input surface (Steiner points on
//! it are allowed), so `TetMesh::envelope` is 0. Needs clean input; `Auto` only picks it for
//! bodies that pass [`is_clean`](super::is_clean).

use std::sync::OnceLock;

use amg_jobs::JobCtx;

use super::mesher::MeshAccumulator;
use super::{SizeField, SurfaceInput, TetMesh, TetMesher};
use crate::FemError;

/// TetGen through `amg-tetwild-sys` (feature `tetgen`), in-process.
///
/// Per body: `-pq<radius_edge>/<min_dihedral>a<V>`, V = volume of the regular tet with edge =
/// the global size (h³ / 6√2). TetGen has no global edge-length target: the volume constraint
/// plus quality refinement give elements of about that size inside, and the input
/// triangulation sets the size on the boundary.
#[derive(Clone, Debug)]
pub struct TetGen {
    /// Largest radius-edge ratio (1.5).
    pub radius_edge: f64,
    /// Smallest dihedral angle, degrees (10).
    pub min_dihedral: f64,
}

impl Default for TetGen {
    fn default() -> Self {
        TetGen {
            radius_edge: 1.5,
            min_dihedral: 10.0,
        }
    }
}

impl TetGen {
    /// Backend name.
    pub const NAME: &'static str = "TetGen";

    /// Volume constraint (mm³) for global element size `h`: the regular tet of edge `h`.
    pub fn max_volume_for(h: f64) -> f64 {
        h * h * h / (6.0 * std::f64::consts::SQRT_2)
    }
}

impl TetMesher for TetGen {
    fn name(&self) -> &'static str {
        Self::NAME
    }

    fn version(&self) -> &'static str {
        static V: OnceLock<String> = OnceLock::new();
        V.get_or_init(amg_tetwild_sys::tetgen::version)
    }

    fn mesh(
        &self,
        input: &SurfaceInput,
        size: &SizeField,
        ctx: &JobCtx,
    ) -> Result<TetMesh, FemError> {
        let total: f64 = input
            .bodies
            .iter()
            .map(|b| b.tris.len().max(1) as f64)
            .sum::<f64>()
            .max(1.0);
        let mut acc = MeshAccumulator::default();
        let mut start = 0.0;
        for b in &input.bodies {
            ctx.checkpoint()?;
            let end = start + b.tris.len().max(1) as f64 / total;
            let sub = ctx.sub(start as f32, end as f32);
            start = end;
            let params = amg_tetwild_sys::tetgen::Params {
                max_volume: Some(Self::max_volume_for(size.global())),
                radius_edge: Some(self.radius_edge),
                min_dihedral: self.min_dihedral,
                ..amg_tetwild_sys::tetgen::Params::default()
            };
            let vertices: Vec<[f64; 3]> = b.positions.iter().map(|p| p.to_array()).collect();
            // TetGen reports no progress: the body's range jumps when it is done.
            let out = amg_tetwild_sys::tetgen::tetrahedralize(&vertices, &b.tris, &params, &|| {
                sub.is_cancelled()
            })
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
                    reason: format!("body {}: no tets", b.body.0),
                });
            }
            acc.push_body(b.body, &out.vertices, &out.tets, 0.0);
            sub.progress(1.0);
        }
        Ok(acc.finish())
    }
}
