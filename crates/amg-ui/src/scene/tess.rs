//! Body tessellators: `BodyGeom` → display mesh, run inside a job (spec §7, note §9).

use std::ops::Range;
use std::sync::Arc;

use amg_core::{Cancelled, Point3};
use amg_doc::BodyGeom;
use amg_doc::stub::IndexedMesh;
use amg_jobs::JobCtx;
use amg_mesh::{EdgeExtractOpts, MeshError};
use amg_render::{EdgeData, MeshData, Polyline};

use crate::select::naming;

/// Display quality of a tessellation. Solid bodies map these to BREP-08 presets
/// ([`quality_preset`](super::solid::quality_preset)); preview bodies are always tessellated at
/// `Preview`.
#[derive(Copy, Clone, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum DisplayQuality {
    /// Coarse, for previews.
    Preview,
    /// The default display quality.
    #[default]
    Normal,
    /// Fine (close-ups, renders).
    Fine,
}

/// Why a tessellation produced nothing.
#[derive(Debug, thiserror::Error)]
pub enum TessellateError {
    /// The geometry could not be tessellated.
    #[error("{0}")]
    Failed(String),
    /// The job was cancelled (a newer geometry superseded it).
    #[error(transparent)]
    Cancelled(#[from] Cancelled),
}

/// What a tessellator hands to the S10 upload: the mesh data plus the sub-id layout.
///
/// Sub-ids follow S10's scene-adapter contract: with `face_ranges` empty (meshes) the face
/// sub-id of a triangle is its index; otherwise face `f` owns triangles `face_ranges[f]`
/// (B-rep, `TessMesh::face_ranges` order, UI-22).
#[derive(Clone, Debug, Default)]
pub struct DisplayMesh {
    /// Upload data (positions rebased to `origin`, f32).
    pub data: MeshData,
    /// Per-face triangle ranges, sorted and disjoint; empty for meshes.
    pub face_ranges: Vec<Range<u32>>,
}

impl DisplayMesh {
    /// Number of triangles.
    pub fn triangle_count(&self) -> u32 {
        u32::try_from(self.data.indices.len() / 3).unwrap_or(u32::MAX)
    }

    /// Face sub-id of triangle `tri` (the triangle itself when there are no face ranges).
    pub fn face_of_triangle(&self, tri: u32) -> Option<u32> {
        if self.face_ranges.is_empty() {
            return (tri < self.triangle_count()).then_some(tri);
        }
        let i = self.face_ranges.partition_point(|r| r.end <= tri);
        let r = self.face_ranges.get(i)?;
        r.contains(&tri)
            .then(|| u32::try_from(i).unwrap_or(u32::MAX))
    }

    /// Number of face sub-ids.
    pub fn face_count(&self) -> u32 {
        if self.face_ranges.is_empty() {
            self.triangle_count()
        } else {
            u32::try_from(self.face_ranges.len()).unwrap_or(u32::MAX)
        }
    }
}

/// A body's display geometry: the triangles and the edge polylines of B-rep (additive, UI-22)
/// and mesh bodies (MESH-31).
#[derive(Clone, Debug, Default)]
pub struct DisplayGeometry {
    /// The triangles.
    pub mesh: DisplayMesh,
    /// Edge polylines drawn with the body; `Polyline::id` is the edge sub-id, or an index
    /// into [`DisplayGeometry::edge_ids`] when that is set. `None` for bodies without edges.
    pub edges: Option<EdgeData>,
    /// For bodies whose edge sub-ids are sparse (mesh bodies: `3 × triangle + corner`), the
    /// sub-id of each `Polyline::id`, strictly ascending (additive, MESH-31). The scene
    /// adapter's pick map translates, so S10 only sees the dense polyline ids.
    pub edge_ids: Option<Vec<u32>>,
}

impl From<DisplayMesh> for DisplayGeometry {
    fn from(mesh: DisplayMesh) -> DisplayGeometry {
        DisplayGeometry {
            mesh,
            edges: None,
            edge_ids: None,
        }
    }
}

/// Converts one kind of `BodyGeom` for display (registered with
/// [`Registrar::tessellator`](crate::module::Registrar::tessellator)).
///
/// The most recently registered tessellator that handles a variant wins; the framework's
/// [`MeshTessellator`] is registered by module `app`, which [`UiRegistry::build`] runs first,
/// so a domain module can replace it.
///
/// [`UiRegistry::build`]: crate::registry::UiRegistry::build
pub trait BodyTessellator: Send + Sync + 'static {
    /// Which `BodyGeom` variants this handles.
    fn handles(&self, geom: &BodyGeom) -> bool;
    /// Runs inside a job; call `ctx.checkpoint()` in long loops. The result is uploaded on
    /// the same job.
    ///
    /// # Errors
    /// [`TessellateError::Failed`] when the geometry cannot be displayed;
    /// [`TessellateError::Cancelled`] after cancellation.
    fn tessellate(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayMesh, TessellateError>;

    /// Triangles and edges (additive, UI-22): what the scene adapter calls. The default is
    /// [`BodyTessellator::tessellate`] without edges.
    ///
    /// # Errors
    /// As [`BodyTessellator::tessellate`].
    fn tessellate_display(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayGeometry, TessellateError> {
        self.tessellate(geom, quality, ctx)
            .map(DisplayGeometry::from)
    }

    /// Whether the output changes with [`DisplayQuality`] (additive, UI-22): only such bodies
    /// are tessellated again when the quality changes.
    fn depends_on_quality(&self) -> bool {
        false
    }

    /// The key of a per-kind quality override (additive, UI-11): when it returns `Some(key)`
    /// and [`SceneAdapter::set_quality_override`](super::SceneAdapter::set_quality_override)
    /// set a quality for `key`, committed bodies of this tessellator use that quality instead
    /// of the scene's. Default `None` (the scene's quality).
    fn quality_key(&self) -> Option<&'static str> {
        None
    }
}

/// Mesh bodies: a direct conversion of the `IndexedMesh` (UI-20). Flat shaded unless the mesh
/// carries vertex normals; rebased to the centre of its bounds (RTE, S10 note §3).
///
/// [`BodyTessellator::tessellate_display`] adds the mesh's boundary, non-manifold and feature
/// edges ([`amg_mesh::extract_edges`] with its default crease angle, MESH-31), one polyline per
/// mesh edge.
#[derive(Debug, Default)]
pub struct MeshTessellator;

impl BodyTessellator for MeshTessellator {
    fn handles(&self, geom: &BodyGeom) -> bool {
        matches!(geom, BodyGeom::Mesh(_))
    }

    fn tessellate(
        &self,
        geom: &BodyGeom,
        _quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayMesh, TessellateError> {
        let BodyGeom::Mesh(mesh) = geom else {
            return Err(TessellateError::Failed("not a mesh body".into()));
        };
        ctx.checkpoint()?;
        let bounds = mesh.aabb();
        let origin = if bounds.is_empty() {
            Point3::ZERO
        } else {
            bounds.center()
        };
        let smooth = mesh.attrs.vertex_normals.is_some();
        let b = mesh.render_buffers(origin, smooth);
        ctx.checkpoint()?;
        // RND-06 caps only closed meshes; closed-and-oriented is the S05 condition (cached per
        // mesh, shared with the section caps; additive, INS-09).
        let body = amg_mesh::MeshBody::from_arc(Arc::clone(mesh));
        let closed =
            amg_features::inspect::section::is_closed_oriented(&body, ctx).unwrap_or(false);
        ctx.checkpoint()?;
        Ok(DisplayMesh {
            data: MeshData {
                origin: b.origin,
                positions: b.positions,
                normals: b.normals,
                indices: b.indices,
                closed,
            },
            face_ranges: Vec::new(),
        })
    }

    fn tessellate_display(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayGeometry, TessellateError> {
        let mut out = DisplayGeometry::from(self.tessellate(geom, quality, ctx)?);
        let BodyGeom::Mesh(mesh) = geom else {
            return Ok(out);
        };
        match mesh_edges(mesh, out.mesh.data.origin, ctx) {
            Ok((edges, ids)) => {
                out.edges = Some(edges);
                out.edge_ids = Some(ids);
            }
            Err(MeshError::Cancelled) => return Err(Cancelled.into()),
            // The body is still worth showing without its edges.
            Err(e) => tracing::warn!("scene: mesh edges are not shown: {e}"),
        }
        Ok(out)
    }
}

/// The edge set of a mesh body as upload data (rebased to `origin`) and the mesh edge id of
/// each polyline.
fn mesh_edges(
    mesh: &IndexedMesh,
    origin: Point3,
    ctx: &JobCtx,
) -> Result<(EdgeData, Vec<u32>), MeshError> {
    let found = amg_mesh::extract_edges(mesh, &EdgeExtractOpts::default(), ctx)?;
    let local = |p: Point3| (p - origin).as_vec3().to_array();
    let mut data = EdgeData {
        origin,
        points: Vec::with_capacity(2 * found.len()),
        polylines: Vec::with_capacity(found.len()),
    };
    let mut ids = Vec::with_capacity(found.len());
    for (i, e) in found.iter().enumerate() {
        if i % (1 << 16) == 0 {
            ctx.checkpoint()?;
        }
        let Some((a, b)) = naming::mesh_edge(mesh, e.id) else {
            continue;
        };
        // Two points per edge and fewer than `u32::MAX / 3` triangles: the casts could only
        // saturate for a mesh far beyond the device's buffer limit, which the upload rejects.
        let first = u32::try_from(data.points.len()).unwrap_or(u32::MAX);
        data.points.extend([local(a), local(b)]);
        data.polylines.push(Polyline {
            first,
            len: 2,
            id: u32::try_from(ids.len()).unwrap_or(u32::MAX),
            closed: false,
        });
        ids.push(e.id);
    }
    Ok((data, ids))
}

/// The tessellator for `geom`: the last registered one that handles it.
pub(crate) fn find(
    list: &[Arc<dyn BodyTessellator>],
    geom: &BodyGeom,
) -> Option<Arc<dyn BodyTessellator>> {
    list.iter().rev().find(|t| t.handles(geom)).cloned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn face_of_triangle_with_and_without_ranges() {
        let mut m = DisplayMesh::default();
        m.data.indices = (0..30).collect();
        assert_eq!(m.triangle_count(), 10);
        assert_eq!(m.face_of_triangle(3), Some(3));
        assert_eq!(m.face_of_triangle(10), None);
        m.face_ranges = vec![0..4, 4..5, 5..10];
        assert_eq!(m.face_count(), 3);
        assert_eq!(m.face_of_triangle(0), Some(0));
        assert_eq!(m.face_of_triangle(3), Some(0));
        assert_eq!(m.face_of_triangle(4), Some(1));
        assert_eq!(m.face_of_triangle(9), Some(2));
        assert_eq!(m.face_of_triangle(10), None);
    }
}
