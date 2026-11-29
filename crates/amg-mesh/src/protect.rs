//! Protected regions for Remesh and Reduce (MESH-33): which faces must stay as they are.
//!
//! The result of both helpers is one flag per face, for [`DecimateOpts::protected_faces`]
//! and [`RemeshOpts::protected_faces`] (combine several with [`or_flags`]).
//!
//! - [`auto_protect_faces`]: the faces of the regions MESH-12 segmentation finds and MESH-24
//!   fits as a plane or a cylinder (by default), so a reduce keeps flat faces flat and holes
//!   round.
//! - [`faces_inside`]: the faces whose centroid lies inside any of a list of closed blocker
//!   meshes (generalized winding number > 0.5).
//!
//! [`DecimateOpts::protected_faces`]: crate::DecimateOpts::protected_faces
//! [`RemeshOpts::protected_faces`]: crate::RemeshOpts::protected_faces

use std::collections::BTreeSet;
use std::sync::Arc;

use amg_core::Point3;
use amg_jobs::JobCtx;
use rayon::prelude::*;

use crate::{
    BvhOpts, DEFAULT_WINDING_BETA, FaceGroupId, FitOpts, IndexedMesh, MeshError, MeshResult,
    MeshSpatial, PrimitiveKind, SegmentOpts, fit_group_primitives, segment_face_groups,
};

/// Options of [`auto_protect_faces`].
#[derive(Clone, Debug, PartialEq)]
pub struct AutoProtectOpts {
    /// Primitive kinds whose regions are protected; default plane and cylinder.
    pub kinds: Vec<PrimitiveKind>,
    /// Segmentation of the regions (MESH-12), default [`SegmentOpts::default`].
    pub segment: SegmentOpts,
    /// Primitive fitting (MESH-24). `None`: [`FitOpts::default`] with the inlier distance
    /// `epsilon` = min(0.1 mm, 1e-3 x the bounding-box diagonal), so a gently curved region is
    /// not mistaken for a plane on a small part.
    pub fit: Option<FitOpts>,
}

impl Default for AutoProtectOpts {
    fn default() -> Self {
        AutoProtectOpts {
            kinds: vec![PrimitiveKind::Plane, PrimitiveKind::Cylinder],
            segment: SegmentOpts::default(),
            fit: None,
        }
    }
}

/// The faces of `m` in regions that segment and fit as one of `opts.kinds`.
///
/// `m` itself is not changed: the segmentation runs on a copy of its positions and triangles
/// (the face groups of `m` are not used). Deterministic.
///
/// # Errors
/// `InvalidOption` for a segmentation or fit option out of range, `Cancelled` when `ctx` is
/// cancelled.
pub fn auto_protect_faces(
    m: &IndexedMesh,
    opts: &AutoProtectOpts,
    ctx: &JobCtx,
) -> MeshResult<Vec<bool>> {
    if m.tris.is_empty() {
        return Ok(Vec::new());
    }
    let mut work = IndexedMesh::new(m.positions.clone(), m.tris.clone())?;
    segment_face_groups(&mut work, &opts.segment, &ctx.sub(0.0, 0.4))?;
    let fit = match &opts.fit {
        Some(f) => f.clone(),
        None => {
            let bb = m.aabb();
            let diag = (bb.max - bb.min).length();
            let mut f = FitOpts::default();
            if diag.is_finite() && diag > 0.0 {
                f.epsilon = (1e-3 * diag).min(f.epsilon);
            }
            f
        }
    };
    let fits = fit_group_primitives(&mut work, &fit, &ctx.sub(0.4, 1.0))?;
    let keep: BTreeSet<FaceGroupId> = fits
        .iter()
        .filter(|(_, r)| opts.kinds.contains(&r.primitive.kind()))
        .map(|(g, _)| *g)
        .collect();
    Ok(work
        .groups
        .per_face()
        .iter()
        .map(|g| keep.contains(g))
        .collect())
}

/// The faces of `m` whose centroid lies inside any of `blockers` (closed, outward-oriented
/// meshes; generalized winding number > 0.5, so slightly open blockers still work).
///
/// # Errors
/// `Cancelled` when `ctx` is cancelled.
pub fn faces_inside(
    m: &IndexedMesh,
    blockers: &[Arc<IndexedMesh>],
    ctx: &JobCtx,
) -> MeshResult<Vec<bool>> {
    let centroids: Vec<Point3> = m
        .tris
        .par_iter()
        .map(|t| {
            (m.positions[t[0] as usize] + m.positions[t[1] as usize] + m.positions[t[2] as usize])
                / 3.0
        })
        .collect();
    let mut inside = vec![false; m.tris.len()];
    let n = blockers.len().max(1) as f32;
    for (i, b) in blockers.iter().enumerate() {
        ctx.checkpoint()?;
        if b.tris.is_empty() {
            continue;
        }
        let bb = b.aabb();
        let in_box = |p: Point3| {
            p.x >= bb.min.x
                && p.y >= bb.min.y
                && p.z >= bb.min.z
                && p.x <= bb.max.x
                && p.y <= bb.max.y
                && p.z <= bb.max.z
        };
        let idx: Vec<usize> = (0..centroids.len())
            .filter(|&f| !inside[f] && in_box(centroids[f]))
            .collect();
        if idx.is_empty() {
            continue;
        }
        let sub = ctx.sub(i as f32 / n, (i as f32 + 1.0) / n);
        let sp = MeshSpatial::build(Arc::clone(b), &BvhOpts::default(), &sub)?;
        sp.prepare_winding(&sub)?;
        let pts: Vec<Point3> = idx.iter().map(|&f| centroids[f]).collect();
        let w = sp.winding_numbers(&pts, DEFAULT_WINDING_BETA);
        for (&f, w) in idx.iter().zip(w) {
            if w > 0.5 {
                inside[f] = true;
            }
        }
    }
    ctx.progress(1.0);
    Ok(inside)
}

/// `a` or `b`, face by face (`None` = no face); the lengths must match.
///
/// # Errors
/// `InvalidOption` when both are given with different lengths.
pub fn or_flags(a: Option<Vec<bool>>, b: Option<Vec<bool>>) -> MeshResult<Option<Vec<bool>>> {
    Ok(match (a, b) {
        (None, x) | (x, None) => x,
        (Some(mut a), Some(b)) => {
            if a.len() != b.len() {
                return Err(MeshError::InvalidOption {
                    name: "protected_faces",
                    reason: format!("{} and {} flags", a.len(), b.len()),
                });
            }
            for (x, y) in a.iter_mut().zip(b) {
                *x |= y;
            }
            Some(a)
        }
    })
}
