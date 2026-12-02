//! The OCCT side of geometry extraction (BREP-17): plane sections, recognised edge curves and
//! silhouettes (SOL-22, S04 R-S04-4).

use amg_core::{Dir3, Plane};
use amg_occt_sys::ffi;

use super::build::oc_frame;
use super::{Occ, curve_from, to_kernel_error};
use crate::KResult;
use crate::extract::RawSeg;
use crate::geom::Curve3;

impl Occ {
    /// The section edges of `self` cut by `plane`, each with the face it lies on.
    pub(crate) fn plane_section(&self, plane: &Plane, tol: f64) -> KResult<Vec<RawSeg>> {
        let raw = ffi::plane_section(&self.shape, self.index(), &oc_frame(plane), tol)
            .map_err(|e| to_kernel_error(&e))?;
        Ok(raw
            .curves
            .into_iter()
            .zip(raw.faces)
            .filter_map(|(curve, face)| {
                let (curve, t0, t1) = curve_from(curve)?;
                Some(RawSeg {
                    curve,
                    t0,
                    t1,
                    face: (face != u32::MAX).then_some(face),
                })
            })
            .collect())
    }

    /// The silhouette curves of `faces` seen along `dir`, trimmed to their faces, each with its
    /// face.
    pub(crate) fn silhouette_section(
        &self,
        faces: &[u32],
        dir: Dir3,
        tol: f64,
    ) -> KResult<Vec<RawSeg>> {
        let raw = ffi::silhouette_section(&self.shape, self.index(), faces, &dir_v3(dir), tol)
            .map_err(|e| to_kernel_error(&e))?;
        Ok(raw
            .curves
            .into_iter()
            .zip(raw.faces)
            .filter_map(|(curve, face)| {
                let (curve, t0, t1) = curve_from(curve)?;
                Some(RawSeg {
                    curve,
                    t0,
                    t1,
                    face: (face != u32::MAX).then_some(face),
                })
            })
            .collect())
    }

    /// Edge `edge`'s curve as a line, circle, ellipse or B-spline (approximated within `tol`
    /// where OCCT has no exact form). `None` for a degenerated edge.
    pub(crate) fn curve_recognised(
        &self,
        edge: u32,
        tol: f64,
    ) -> KResult<Option<(Curve3, f64, f64)>> {
        let raw =
            ffi::edge_curve_recognised(self.index(), edge, tol).map_err(|e| to_kernel_error(&e))?;
        Ok(curve_from(raw))
    }
}

pub(super) fn dir_v3(d: Dir3) -> ffi::V3 {
    let v = d.get();
    ffi::V3 {
        x: v.x,
        y: v.y,
        z: v.z,
    }
}
