//! The edges of a mesh worth drawing and picking (MESH-31): open boundaries, non-manifold edges
//! and feature edges.
//!
//! An edge is a pair of vertex indices shared by the corners of one or more triangles. Its id is
//! the smallest `3 × triangle + corner` among those corners (corner `k`: the side from vertex
//! `k` to vertex `k + 1`), the S01 mesh edge id.
//!
//! - One corner: a boundary edge. Three or more: a non-manifold edge.
//! - Two corners are a feature edge
//!   - on a segmented mesh (MESH-12: the faces lie in at least two groups, one of them from
//!     [`GroupOrigin::Segmentation`]) when the two faces are in different groups; the groups
//!     decide alone, the crease angle is not used;
//!   - otherwise when the angle between the face normals is above
//!     [`EdgeExtractOpts::crease_angle`]. The second normal is flipped when both faces run
//!     along the edge in the same direction, so an inconsistently oriented flat surface has no
//!     crease. A zero-area face has no normal and makes no crease.
//!
//! Triangles that repeat a vertex index are ignored. Vertices are not welded here: a triangle
//! soup is all boundary. The result does not depend on the thread count.

use amg_core::Vec3;
use amg_jobs::JobCtx;
use rayon::prelude::*;

use crate::error::{MeshError, MeshResult};
use crate::groups::{FaceGroupId, GroupOrigin};
use crate::{FaceId, IndexedMesh};

/// Work items between two cancellation checkpoints, and per parallel task.
const CHUNK: usize = 1 << 16;
/// Key of a corner that takes no part (a triangle with a repeated vertex).
const SKIP: u64 = u64::MAX;

/// Options of [`extract_edges`].
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeExtractOpts {
    /// An edge between two faces whose normals differ by more than this is a feature edge,
    /// radians (in `(0, pi]`). Not used on a segmented mesh.
    pub crease_angle: f64,
}

impl Default for EdgeExtractOpts {
    fn default() -> Self {
        EdgeExtractOpts {
            crease_angle: 30f64.to_radians(),
        }
    }
}

/// Why an edge is in the set.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub enum MeshEdgeKind {
    /// Used by one triangle.
    Boundary,
    /// Used by three or more triangle corners.
    NonManifold,
    /// A face-group border or a crease between two triangles.
    Feature,
}

/// One edge of the set.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash)]
pub struct MeshEdge {
    /// `3 × triangle + corner`, the smallest of the corners that share the edge.
    pub id: u32,
    /// Why it is in the set.
    pub kind: MeshEdgeKind,
}

/// The boundary, non-manifold and feature edges of `m`, each once, ascending by id.
///
/// # Errors
/// `InvalidOption` for a crease angle out of range, `TooLarge` when the corner ids do not fit
/// in `u32`, `Cancelled` when `ctx` is cancelled.
pub fn extract_edges(
    m: &IndexedMesh,
    opts: &EdgeExtractOpts,
    ctx: &JobCtx,
) -> MeshResult<Vec<MeshEdge>> {
    if !(opts.crease_angle > 0.0 && opts.crease_angle <= std::f64::consts::PI) {
        return Err(MeshError::InvalidOption {
            name: "crease_angle",
            reason: format!("must be in (0, pi], got {}", opts.crease_angle),
        });
    }
    let n = m.tris.len();
    if n >= u32::MAX as usize / 3 {
        return Err(MeshError::TooLarge { count: n });
    }
    ctx.checkpoint()?;

    // (undirected vertex pair, corner), sorted: the corners of one edge become one run whose
    // first element is the smallest corner.
    let mut corners = vec![(SKIP, 0u32); 3 * n];
    corners
        .par_chunks_mut(3)
        .zip(m.tris.par_iter())
        .enumerate()
        .with_min_len(CHUNK)
        .for_each(|(f, (out, t))| {
            if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
                return;
            }
            for (k, slot) in out.iter_mut().enumerate() {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let (lo, hi) = (a.min(b), a.max(b));
                // `3 n < u32::MAX` was checked above.
                *slot = ((u64::from(lo) << 32) | u64::from(hi), (3 * f + k) as u32);
            }
        });
    ctx.checkpoint()?;
    corners.par_sort_unstable();
    ctx.checkpoint()?;

    let groups = segmentation_groups(m);
    let cos_crease = opts.crease_angle.cos();
    let normal = |corner: u32| -> Vec3 { m.face_normal(FaceId(corner / 3)) };
    let starts_forward = |corner: u32| {
        let t = m.tris[(corner / 3) as usize];
        let k = (corner % 3) as usize;
        t[k] < t[(k + 1) % 3]
    };
    let mut out = Vec::new();
    for (i, run) in corners.chunk_by(|a, b| a.0 == b.0).enumerate() {
        if i % CHUNK == 0 {
            ctx.checkpoint()?;
        }
        if run[0].0 == SKIP {
            continue;
        }
        let kind = match *run {
            [_] => MeshEdgeKind::Boundary,
            [(_, a), (_, b)] => {
                let feature = if let Some(g) = groups {
                    g[(a / 3) as usize] != g[(b / 3) as usize]
                } else {
                    let (na, nb) = (normal(a), normal(b));
                    let flip = if starts_forward(a) == starts_forward(b) {
                        -1.0
                    } else {
                        1.0
                    };
                    na != Vec3::ZERO && nb != Vec3::ZERO && flip * na.dot(nb) < cos_crease
                };
                if !feature {
                    continue;
                }
                MeshEdgeKind::Feature
            }
            _ => MeshEdgeKind::NonManifold,
        };
        out.push(MeshEdge { id: run[0].1, kind });
    }
    ctx.checkpoint()?;
    out.par_sort_unstable_by_key(|e| e.id);
    ctx.checkpoint()?;
    Ok(out)
}

/// The per-face groups when they come from a segmentation: at least two groups hold faces and
/// one of them has origin [`GroupOrigin::Segmentation`].
fn segmentation_groups(m: &IndexedMesh) -> Option<&[FaceGroupId]> {
    let per_face = m.groups.per_face();
    if per_face.len() != m.tris.len() {
        return None;
    }
    let first = *per_face.first()?;
    let (mut several, mut segmented, mut previous) = (false, false, None);
    // Runs of equal ids are common: look each run up once.
    for &g in per_face {
        if previous == Some(g) {
            continue;
        }
        previous = Some(g);
        several |= g != first;
        segmented |= m
            .groups
            .info(g)
            .is_some_and(|i| i.origin == GroupOrigin::Segmentation);
        if several && segmented {
            return Some(per_face);
        }
    }
    None
}
