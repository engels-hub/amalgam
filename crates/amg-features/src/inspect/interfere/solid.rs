//! The solid–solid pair test (S05 §5 step 3) through S02 `BrepKernel::interference`, and the
//! fine tessellation that mixed pairs and surface bodies use (step 4).

use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use amg_brep::{BrepKernel, KernelConfig, KernelError, OcctKernel, Shape, TessQuality};
use amg_core::{Aabb3, Transform, Volume};
use amg_jobs::JobCtx;
use amg_mesh::{IndexedMesh, MeshBody};

use super::mesh::PairOutcome;
use super::{Contact, InterferenceOpts};
use crate::inspect::InspectError;
use crate::inspect::measure::Exactness;

/// Linear deflection of the fine tessellation as a fraction of the bounds' diagonal (the
/// BREP-08 fine preset, [`TessQuality::export`]; the same as INS-07's mixed distances).
const FINE_RELATIVE: f64 = 1e-4;
/// Largest linear deflection of the fine tessellation, mm.
const FINE_MAX: f64 = 0.01;

fn kernel() -> &'static OcctKernel {
    static KERNEL: OnceLock<OcctKernel> = OnceLock::new();
    KERNEL.get_or_init(|| OcctKernel::new(KernelConfig::default()))
}

/// Kernel calls of this module run one at a time (pairs are checked in parallel; the kernel
/// parallelises its booleans itself).
static KERNEL_LOCK: Mutex<()> = Mutex::new(());

fn error(e: KernelError) -> InspectError {
    match e {
        KernelError::Cancelled => InspectError::Cancelled,
        KernelError::BackendUnavailable => InspectError::BackendUnavailable,
        KernelError::NonRigid => InspectError::NonRigidTransform,
        other => InspectError::Brep(other.to_string()),
    }
}

/// The linear deflection of the fine tessellation of a shape with this bounds diagonal, mm.
pub(super) fn fine_deflection(diagonal: f64) -> f64 {
    (FINE_RELATIVE * diagonal).clamp(1e-7, FINE_MAX)
}

/// The welded fine tessellation of `shape` in its own space, and its deflection.
pub(super) fn tessellate(shape: &Shape, ctx: &JobCtx) -> Result<(MeshBody, f64), InspectError> {
    if !amg_brep::OCCT_BACKEND {
        return Err(InspectError::BackendUnavailable);
    }
    let deflection = fine_deflection(shape.bbox().diagonal());
    let quality = TessQuality {
        linear: deflection,
        relative: false,
        max_linear_abs: None,
        ..TessQuality::export()
    };
    ctx.checkpoint()?;
    let tess = {
        let _g = KERNEL_LOCK.lock().unwrap_or_else(PoisonError::into_inner);
        kernel().tessellate(shape, &quality, ctx).map_err(error)?
    };
    let (positions, tris, _) = tess.to_indexed_parts();
    let mesh = IndexedMesh::new(positions, tris)?;
    Ok((MeshBody::from_arc(Arc::new(mesh)), deflection))
}

/// The display tessellation of a world-space shape (the highlighted shared volume).
fn region_mesh(shape: &Shape, ctx: &JobCtx) -> Option<Arc<IndexedMesh>> {
    let tess = kernel()
        .tessellate(shape, &TessQuality::display(), ctx)
        .ok()?;
    let (positions, tris, _) = tess.to_indexed_parts();
    IndexedMesh::new(positions, tris).ok().map(Arc::new)
}

/// Two solids (both have solids). `None`: no contact.
pub(super) fn pair(
    a: &Shape,
    ta: &Transform,
    b: &Shape,
    tb: &Transform,
    opts: &InterferenceOpts,
    ctx: &JobCtx,
) -> Result<Option<PairOutcome>, InspectError> {
    if !amg_brep::OCCT_BACKEND {
        return Err(InspectError::BackendUnavailable);
    }
    let aw = a.transformed(ta).map_err(error)?;
    let bw = b.transformed(tb).map_err(error)?;
    ctx.checkpoint()?;
    let _g = KERNEL_LOCK.lock().unwrap_or_else(PoisonError::into_inner);
    let common = kernel().interference(&aw, &bw, ctx).map_err(error)?;
    if let Some(common) = common
        && !common.shape.solids().is_empty()
    {
        let props = kernel().mass_props(&common.shape).map_err(error)?;
        let v = props.volume;
        if v > opts.touch_volume {
            let bounds: Aabb3 = common.shape.bbox();
            let region = if opts.keep_regions {
                region_mesh(&common.shape, ctx)
            } else {
                None
            };
            return Ok(Some(PairOutcome {
                contact: Contact::Interfering {
                    volume: Some(Volume::mm3(v)),
                    exactness: Exactness::Exact,
                },
                at: (!bounds.is_empty()).then(|| bounds.center()),
                region,
                no_volume: None,
            }));
        }
    }
    ctx.checkpoint()?;
    let d = kernel().distance(&aw, &bw).map_err(error)?;
    if d.distance <= opts.tolerance {
        return Ok(Some(PairOutcome {
            contact: Contact::Touching,
            at: Some((d.on_a + d.on_b) * 0.5),
            region: None,
            no_volume: None,
        }));
    }
    Ok(None)
}
