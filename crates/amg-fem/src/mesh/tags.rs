//! Patch transfer from the input triangles to the tet boundary (note §4.2), backend-independent.
//!
//! For each boundary facet of a body:
//! 1. its centroid's nearest input triangle gives the *centroid patch*;
//! 2. each corner gets its *near patches*: the patches of all input triangles within
//!    `d_min + δ` of it, where `d_min` is the corner's distance to the input surface and the
//!    tolerance `δ = max(2.5 · envelope, 1e-6 · body diagonal)` covers the mesher's envelope
//!    (a facet within ε of the surface that cuts a right-angle edge has its corners within 2ε
//!    of that edge, so such corners see both patches);
//! 3. a patch near all three corners is one the whole facet lies on: the facet takes the
//!    centroid patch if it is one of them, else the smallest of them;
//! 4. if no patch is near all three corners, the facet straddles a patch edge: it takes the
//!    centroid patch. Across a smooth (tangent) patch edge that is the normal case for a mesher
//!    that does not follow patch edges; if the input normals at the corners' closest points
//!    differ by more than [`FEATURE_ANGLE`], the facet cuts a *feature* edge that the mesher
//!    rounded (fTetWild inside its envelope) and counts as *ambiguous*
//!    ([`TagReport::ambiguous`], `QualityReport::ambiguous_tags`).
//!
//! Corners near two or more patches are *edge nodes* (`TetMesh::edge_nodes`, for edge and
//! vertex BCs, note §6.1). TetGen keeps the input triangles, so there the transfer is exact.

use std::collections::BTreeMap;
use std::sync::Arc;

use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::{BvhOpts, IndexedMesh, MeshError, MeshSpatial};
use rayon::prelude::*;
use smallvec::SmallVec;

use super::{NodeId, SurfaceInput, TetMesh};
use crate::{BodyIx, FemError, PatchId};

/// Dihedral angle above which a patch edge is a feature (sharp) edge: 30°, the default of
/// S07 `SegmentOpts::angle_threshold`.
pub const FEATURE_ANGLE: f64 = std::f64::consts::FRAC_PI_6;

/// Result of [`transfer_patches`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TagReport {
    /// Boundary facets tagged.
    pub facets: usize,
    /// Facets cutting a feature edge: no patch common to their three corners and input normals
    /// at the corners more than [`FEATURE_ANGLE`] apart (they took the centroid's patch).
    pub ambiguous: usize,
}

impl TagReport {
    /// `ambiguous / facets` (0 without facets).
    pub fn ambiguous_fraction(&self) -> f64 {
        if self.facets == 0 {
            0.0
        } else {
            self.ambiguous as f64 / self.facets as f64
        }
    }
}

/// Assigns a patch to every boundary facet of `m` from the input triangles of its body and
/// recomputes `m.edge_nodes`; stores and returns the [`TagReport`].
///
/// # Errors
/// [`FemError::InvalidInput`] if a meshed body has no input surface,
/// [`FemError::Cancelled`].
pub fn transfer_patches(
    m: &mut TetMesh,
    input: &SurfaceInput,
    ctx: &JobCtx,
) -> Result<TagReport, FemError> {
    let mut by_body: BTreeMap<BodyIx, Vec<usize>> = BTreeMap::new();
    for (i, f) in m.boundary.iter().enumerate() {
        by_body.entry(f.body).or_default().push(i);
    }
    let mut report = TagReport::default();
    let mut edge_nodes: Vec<u32> = Vec::new();
    let n_bodies = by_body.len().max(1) as f32;
    for (k, (body, facets)) in by_body.into_iter().enumerate() {
        ctx.checkpoint()?;
        let sub = ctx.sub(k as f32 / n_bodies, (k + 1) as f32 / n_bodies);
        let surf = input.body(body).ok_or_else(|| {
            FemError::InvalidInput(format!("no input surface for body {}", body.0))
        })?;
        let mesh =
            IndexedMesh::new(surf.positions.clone(), surf.tris.clone()).map_err(map_mesh_err)?;
        let diag = mesh.aabb().diagonal();
        let spatial =
            MeshSpatial::build(Arc::new(mesh), &BvhOpts::default(), &sub).map_err(map_mesh_err)?;
        sub.progress(0.2);
        let delta = (2.5 * m.envelope).max(1e-6 * diag);

        // Corners of this body's facets, deduplicated.
        let mut corners: Vec<u32> = facets
            .iter()
            .flat_map(|&i| {
                let f = m.boundary[i];
                let c = m.elems.corners(f.elem as usize);
                super::TET_FACES[usize::from(f.face & 3)].map(|j| c[j])
            })
            .collect();
        corners.sort_unstable();
        corners.dedup();
        let near: Vec<SmallVec<[PatchId; 4]>> = corners
            .par_iter()
            .map(|&n| near_patches(&spatial, &surf.patch, m.nodes[n as usize], delta))
            .collect();
        ctx.checkpoint()?;
        sub.progress(0.6);
        let near_of = |n: u32| -> &SmallVec<[PatchId; 4]> {
            let ix = corners.binary_search(&n).unwrap_or(0);
            &near[ix]
        };
        let assigned: Vec<(PatchId, bool)> = facets
            .par_iter()
            .map(|&i| {
                let f = m.boundary[i];
                let c = m.elems.corners(f.elem as usize);
                let tri = super::TET_FACES[usize::from(f.face & 3)].map(|j| c[j]);
                let centroid = tri
                    .iter()
                    .map(|&n| m.nodes[n as usize])
                    .fold(Vec3::ZERO, |a, p| a + p)
                    / 3.0;
                let cp = spatial
                    .closest_point(centroid, f64::INFINITY)
                    .map_or(surf.patch.first().copied().unwrap_or(PatchId(0)), |h| {
                        surf.patch[h.face.0 as usize]
                    });
                let common: SmallVec<[PatchId; 4]> = near_of(tri[0])
                    .iter()
                    .copied()
                    .filter(|p| near_of(tri[1]).contains(p) && near_of(tri[2]).contains(p))
                    .collect();
                if common.is_empty() {
                    let cos_feature = FEATURE_ANGLE.cos();
                    let normals: SmallVec<[Vec3; 3]> = tri
                        .iter()
                        .filter_map(|&n| {
                            let hit = spatial.closest_point(m.nodes[n as usize], f64::INFINITY)?;
                            let mesh = spatial.mesh();
                            let [a, b, c] =
                                mesh.tris[hit.face.0 as usize].map(|i| mesh.positions[i as usize]);
                            (b - a).cross(c - a).try_normalize()
                        })
                        .collect();
                    let sharp = normals
                        .iter()
                        .enumerate()
                        .any(|(i, a)| normals[i + 1..].iter().any(|b| a.dot(*b) < cos_feature));
                    (cp, sharp)
                } else if common.contains(&cp) {
                    (cp, false)
                } else {
                    (common[0], false)
                }
            })
            .collect();
        for (&i, &(patch, ambiguous)) in facets.iter().zip(&assigned) {
            m.boundary[i].patch = patch;
            report.facets += 1;
            report.ambiguous += usize::from(ambiguous);
        }
        edge_nodes.extend(
            corners
                .iter()
                .zip(&near)
                .filter(|(_, p)| p.len() >= 2)
                .map(|(&n, _)| n),
        );
        sub.progress(1.0);
    }
    edge_nodes.sort_unstable();
    edge_nodes.dedup();
    m.edge_nodes = edge_nodes.into_iter().map(NodeId).collect();
    m.tags = report.clone();
    Ok(report)
}

/// Patches of the input triangles within `d_min + delta` of `p`, ascending.
fn near_patches(
    spatial: &MeshSpatial,
    patch: &[PatchId],
    p: Point3,
    delta: f64,
) -> SmallVec<[PatchId; 4]> {
    let mut out: SmallVec<[PatchId; 4]> = SmallVec::new();
    let Some(hit) = spatial.closest_point(p, f64::INFINITY) else {
        return out;
    };
    let r = hit.dist_sq.sqrt() + delta;
    let mut faces = Vec::new();
    spatial.faces_in_aabb(
        &Aabb3::new(p - Vec3::splat(r), p + Vec3::splat(r)),
        &mut faces,
    );
    let mesh = spatial.mesh();
    for f in faces {
        let pid = patch[f.0 as usize];
        if out.contains(&pid) {
            continue;
        }
        let [a, b, c] = mesh.tris[f.0 as usize].map(|i| mesh.positions[i as usize]);
        if point_triangle_dist_sq(p, a, b, c) <= r * r {
            out.push(pid);
        }
    }
    out.sort_unstable();
    out
}

/// Squared distance from `p` to triangle `abc` (Ericson, Real-Time Collision Detection §5.1.5).
pub(crate) fn point_triangle_dist_sq(p: Point3, a: Point3, b: Point3, c: Point3) -> f64 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length_squared();
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length_squared();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (p - (a + ab * v)).length_squared();
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length_squared();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (p - (a + ac * w)).length_squared();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (p - (b + (c - b) * w)).length_squared();
    }
    let denom = va + vb + vc;
    if denom.abs() <= f64::MIN_POSITIVE {
        // Degenerate triangle: distance to its longest edge.
        let seg = |s: Point3, e: Point3| {
            let d = e - s;
            let t = if d.length_squared() > 0.0 {
                ((p - s).dot(d) / d.length_squared()).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (p - (s + d * t)).length_squared()
        };
        return seg(a, b).min(seg(b, c)).min(seg(c, a));
    }
    let v = vb / denom;
    let w = vc / denom;
    (p - (a + ab * v + ac * w)).length_squared()
}

fn map_mesh_err(e: MeshError) -> FemError {
    match e {
        MeshError::Cancelled => FemError::Cancelled,
        other => FemError::InvalidInput(format!("input surface: {other}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn point_triangle_distance_regions() {
        let (a, b, c) = (Point3::ZERO, Point3::X, Point3::Y);
        let d = |p: Point3| point_triangle_dist_sq(p, a, b, c);
        assert!((d(Point3::new(0.25, 0.25, 2.0)) - 4.0).abs() < 1e-12);
        assert!((d(Point3::new(-1.0, -1.0, 0.0)) - 2.0).abs() < 1e-12);
        assert!((d(Point3::new(2.0, 0.0, 0.0)) - 1.0).abs() < 1e-12);
        assert!((d(Point3::new(0.5, -1.0, 0.0)) - 1.0).abs() < 1e-12);
        assert!((d(Point3::new(1.0, 1.0, 0.0)) - 0.5).abs() < 1e-12);
        // Degenerate (collinear) triangle.
        let e =
            point_triangle_dist_sq(Point3::new(0.5, 1.0, 0.0), a, b, Point3::new(2.0, 0.0, 0.0));
        assert!((e - 1.0).abs() < 1e-12);
    }
}
