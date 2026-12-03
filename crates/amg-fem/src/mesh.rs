//! Analysis surface, tet-mesh settings and quality report.
//!
//! FEM-01 added the settings and the report (record data), FEM-13 the analysis surface
//! ([`SurfaceInput`], [`PatchInfo`], [`SurfaceProjector`]) that targets are resolved against.
//! FEM-02 added meshing: the [`TetMesh`], the global [`SizeField`], the [`TetMesher`] backends
//! (fTetWild in-process through `amg-tetwild-sys`, feature `tetwild`; TetGen behind `tetgen`),
//! [`transfer_patches`] and [`tet_mesh`]. FEM-14 adds TET10 promotion and local sizing.

mod mesher;
mod size;
mod tags;
mod tet;
#[cfg(feature = "tetgen")]
mod tetgen;

pub use mesher::{FTetWild, TetMesher, is_clean, mesher, tet_mesh};
pub use size::SizeField;
pub use tags::{FEATURE_ANGLE, TagReport, transfer_patches};
pub use tet::{BoundaryFacet, NodeId, TET_FACES, TetElems, TetMesh, UNASSIGNED_PATCH, tet_volume};
#[cfg(feature = "tetgen")]
pub use tetgen::TetGen;

use std::collections::BTreeMap;

use amg_core::{Point3, Vec3};
use serde::{Deserialize, Serialize};

use crate::{BodyIx, PatchId};

/// The analysis surface of a model: one closed triangle surface per body, a patch per
/// triangle (built by `amg_features::sim::study_geometry`; the input of the mesher, FEM-02).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceInput {
    /// The bodies, in `BodyIx` order (`bodies[i].body == BodyIx(i)`).
    pub bodies: Vec<SurfaceBody>,
}

impl SurfaceInput {
    /// The surface of body `ix`.
    pub fn body(&self, ix: BodyIx) -> Option<&SurfaceBody> {
        self.bodies
            .get(usize::from(ix.0))
            .filter(|b| b.body == ix)
            .or_else(|| self.bodies.iter().find(|b| b.body == ix))
    }

    /// Total triangle count.
    pub fn triangle_count(&self) -> usize {
        self.bodies.iter().map(|b| b.tris.len()).sum()
    }
}

/// The surface of one body, world frame, mm.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceBody {
    /// The body.
    pub body: BodyIx,
    /// Welded vertex positions (a vertex on a patch border is shared by both patches).
    pub positions: Vec<Point3>,
    /// Triangles, counter-clockwise seen from outside.
    pub tris: Vec<[u32; 3]>,
    /// Patch per triangle (`len == tris.len()`).
    pub patch: Vec<PatchId>,
    /// Patch kind for frames and sizing: plane / cylinder (axis, radius) / other.
    pub patch_info: BTreeMap<PatchId, PatchInfo>,
}

impl SurfaceBody {
    /// The corner positions of triangle `t`.
    ///
    /// # Panics
    /// If `t` or one of its vertex indices is out of range.
    pub fn triangle(&self, t: usize) -> [Point3; 3] {
        self.tris[t].map(|v| self.positions[v as usize])
    }

    /// Indices of the triangles of `patch`, ascending.
    pub fn patch_triangles(&self, patch: PatchId) -> impl Iterator<Item = usize> + '_ {
        self.patch
            .iter()
            .enumerate()
            .filter(move |(_, p)| **p == patch)
            .map(|(t, _)| t)
    }

    /// Area of `patch`'s triangles, mm² (0 for an unknown patch).
    pub fn patch_area(&self, patch: PatchId) -> f64 {
        self.patch_triangles(patch)
            .map(|t| triangle_area(&self.triangle(t)))
            .sum()
    }

    /// Signed volume enclosed by the surface (divergence theorem), mm³; the reference for the
    /// mesh volume check (positive for a closed outward surface).
    pub fn signed_volume(&self) -> f64 {
        self.tris
            .iter()
            .map(|t| {
                let [a, b, c] = t.map(|v| self.positions[v as usize]);
                a.dot(b.cross(c)) / 6.0
            })
            .sum()
    }

    /// The patches of this body, ascending, without duplicates.
    pub fn patches(&self) -> Vec<PatchId> {
        let mut v = self.patch.clone();
        v.sort_unstable();
        v.dedup();
        v
    }
}

/// Area of a triangle, mm².
pub fn triangle_area(t: &[Point3; 3]) -> f64 {
    0.5 * (t[1] - t[0]).cross(t[2] - t[0]).length()
}

/// What kind of surface a patch is, in the world frame (pin and symmetry frames, sizing).
#[derive(Clone, Debug, PartialEq)]
pub enum PatchInfo {
    /// Planar; `normal` is the unit outward normal.
    Plane {
        /// A point on the plane, mm.
        origin: Point3,
        /// Unit outward normal.
        normal: Vec3,
    },
    /// Cylindrical.
    Cylinder {
        /// A point on the axis, mm.
        origin: Point3,
        /// Unit axis direction.
        axis: Vec3,
        /// Radius, mm.
        radius: f64,
    },
    /// Curved, with the smallest radius of curvature (from the B-rep or a mesh fit), mm.
    Curved {
        /// Smallest radius of curvature, mm.
        min_radius: f64,
    },
    /// Unknown or free-form.
    Other,
}

/// Exact surface for mid-node snapping (implemented in `amg-features::sim`).
pub trait SurfaceProjector: Send + Sync {
    /// Closest point on the exact surface of `patch` near `p`; `None` if projection fails
    /// (the mid-node stays straight).
    fn project(&self, body: BodyIx, patch: PatchId, p: Point3) -> Option<Point3>;
}

/// Mesh settings of a study. Defaults copy Fusion (note §2, §4.3).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MeshSettings {
    /// Global element size.
    pub size: SizeMode,
    /// Smallest element size as a fraction of the global size (0.2).
    pub min_size_ratio: f64,
    /// Size ratio of adjacent elements (1.5).
    pub growth: f64,
    /// Curvature refinement: max angle per element on curved patches, rad (30°); `None` = off.
    pub curvature: Option<f64>,
    /// Local sizes on patches (FEM-14).
    pub local: Vec<LocalSize>,
    /// Element order (quadratic by default).
    pub order: ElementOrder,
    /// Which mesher to run.
    pub mesher: MesherChoice,
}

impl MeshSettings {
    /// blake3 of the canonical JSON of the settings (part of the mesh cache key, FEM-14).
    pub fn cache_key(&self) -> [u8; 32] {
        let json = serde_json::to_vec(self).unwrap_or_default();
        let mut h = blake3::Hasher::new();
        h.update(b"amg-fem MeshSettings 1");
        h.update(&json);
        *h.finalize().as_bytes()
    }
}

impl Default for MeshSettings {
    fn default() -> Self {
        MeshSettings {
            size: SizeMode::ModelBased { percent: 10.0 },
            min_size_ratio: 0.2,
            growth: 1.5,
            curvature: Some(std::f64::consts::FRAC_PI_6),
            local: Vec::new(),
            order: ElementOrder::Quadratic,
            mesher: MesherChoice::Auto,
        }
    }
}

/// How the global element size is given.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SizeMode {
    /// Percent of the largest bounding-box side of the study bodies (Fusion's slider, 10 %).
    ModelBased {
        /// Percent (0..100].
        percent: f64,
    },
    /// Absolute size.
    Absolute {
        /// Element size, mm.
        mm: f64,
    },
}

/// A local element size on some patches.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LocalSize {
    /// The patches.
    pub patches: Vec<(BodyIx, PatchId)>,
    /// Element size, mm.
    pub size: f64,
}

/// Element order.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ElementOrder {
    /// TET4.
    Linear,
    /// TET10 (default).
    Quadratic,
}

/// Mesher selection (QUESTIONS #71).
#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MesherChoice {
    /// TetGen for clean closed input (if built in), fTetWild otherwise.
    Auto,
    /// fTetWild.
    FTetWild,
    /// TetGen (cargo feature `tetgen`).
    TetGen,
}

/// Mesh quality summary (stored in the results header; filled by FEM-14).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct QualityReport {
    /// Element count.
    pub elements: usize,
    /// Node count.
    pub nodes: usize,
    /// Structural DOF count.
    pub dofs: usize,
    /// Smallest radius ratio.
    pub radius_ratio_min: f64,
    /// Median radius ratio.
    pub radius_ratio_median: f64,
    /// Smallest dihedral angle, rad.
    pub dihedral_min: f64,
    /// Largest aspect ratio.
    pub aspect_max: f64,
    /// Histogram of the Jacobian ratio in bins of 0.1.
    pub jacobian_ratio_hist: [u32; 10],
    /// Elements with radius ratio < 0.1 or dihedral < 5° (inverted ones included).
    pub poor: usize,
    /// Elements with det J ≤ 0 anywhere (the solver refuses if > 0).
    pub inverted: usize,
    /// Curved (snapped) elements.
    pub curved: usize,
    /// Elements straightened after snapping.
    pub straightened: usize,
    /// Boundary facets whose patch tag was ambiguous.
    pub ambiguous_tags: usize,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn surface_body_patches_and_areas() {
        // A unit square split into two triangles, each its own patch.
        let b = SurfaceBody {
            body: BodyIx(0),
            positions: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(1.0, 1.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
            ],
            tris: vec![[0, 1, 2], [0, 2, 3]],
            patch: vec![PatchId(7), PatchId(3)],
            patch_info: BTreeMap::new(),
        };
        assert_eq!(b.patches(), vec![PatchId(3), PatchId(7)]);
        assert!((b.patch_area(PatchId(7)) - 0.5).abs() < 1e-15);
        assert!(b.patch_area(PatchId(99)) <= 0.0);
        assert_eq!(b.patch_triangles(PatchId(3)).collect::<Vec<_>>(), vec![1]);
        let input = SurfaceInput { bodies: vec![b] };
        assert!(input.body(BodyIx(0)).is_some());
        assert!(input.body(BodyIx(1)).is_none());
        assert_eq!(input.triangle_count(), 2);
    }

    #[test]
    fn defaults_follow_fusion() {
        let s = MeshSettings::default();
        assert_eq!(s.size, SizeMode::ModelBased { percent: 10.0 });
        assert_eq!(s.order, ElementOrder::Quadratic);
        assert_eq!(s.mesher, MesherChoice::Auto);
        let json = serde_json::to_string(&s).unwrap();
        assert_eq!(serde_json::from_str::<MeshSettings>(&json).unwrap(), s);
        let q = QualityReport::default();
        let json = serde_json::to_string(&q).unwrap();
        assert_eq!(serde_json::from_str::<QualityReport>(&json).unwrap(), q);
    }
}
