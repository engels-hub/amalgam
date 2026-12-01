//! The OCCT side of the surface repair ops (R-S04-9, S04 SOL-27): N-sided patch and face
//! orientation reversal.

use amg_jobs::JobCtx;
use amg_occt_sys::ffi;

use super::boolean::{list, status};
use super::ops::take;
use super::{Occ, progress_sink, to_kernel_error};
use crate::KResult;
use crate::heal::HealOutcome;
use crate::ops::RawHistory;

/// The result of a finished op, or its status with the shape it holds (if any) when it failed.
fn outcome(op: &ffi::OcOp) -> KResult<HealOutcome<(Occ, RawHistory)>> {
    let st = status(op)?;
    if st.cancelled || !st.errors.is_empty() {
        let partial = Occ::new(ffi::op_shape(op).map_err(|e| to_kernel_error(&e))?);
        let partial = (!partial.is_null()).then(|| crate::Shape::from_occ(partial));
        return Ok(Err((st, partial)));
    }
    take(op).map(Ok)
}

impl Occ {
    /// One face over the closed loop of the boundary edges (`BRepOffsetAPI_MakeFilling`, or a
    /// plane), on private copies (category C). `continuity`: 0 C0, 1 G1, 2 G2.
    pub(crate) fn fill_patch(
        boundary: &[&Occ],
        supports: &[&Occ],
        continuity: u8,
        ctx: &JobCtx,
    ) -> KResult<HealOutcome<(Occ, RawHistory)>> {
        let boundary = list(boundary)?;
        let supports = list(supports)?;
        let sink = progress_sink(ctx);
        let op = ffi::fill_patch_op(&boundary, &supports, continuity, &sink)
            .map_err(|e| to_kernel_error(&e))?;
        outcome(&op)
    }

    /// `self` with the shells of `faces` (free faces alone) reversed, on a private copy
    /// (category C).
    pub(crate) fn reverse_faces(&self, faces: &[u32]) -> KResult<HealOutcome<(Occ, RawHistory)>> {
        let op = ffi::reverse_faces_op(&self.shape, self.index(), faces)
            .map_err(|e| to_kernel_error(&e))?;
        outcome(&op)
    }
}
