//! Implicit (SDF) bodies UI (lane C, S08 `amg-ui::implicit`).
//!
//! IMP-13: the [`ImplicitTessellator`] displays `BodyGeom::Implicit` bodies. The scene adapter
//! runs it in a job ("Display body", shown by the status-bar activity indicator after the
//! busy grace), latest-wins per body, and keeps the old mesh visible until the new one is
//! uploaded, so the UI thread never meshes. The mesh is IMP-04's dual-contouring mesh (raw, no
//! decimation) at a cell size from the [`DisplayQuality`] ([`display_cell_size`]), shared
//! through the `amg_features::implicit` mesh cache with every other display of the same graph.
//!
//! The implicit primitives are created with the `implicit.primitive` generic dialog
//! (registered in `amg_features::implicit`, Design > Solid > Create).
//!
//! IMP-05: [`preview`] ray-marches implicit bodies into the S10 external layer while they are
//! edited (dialog previews) or not yet meshed; see [`preview::RayMarchLayer`].
//! IMP-08: the modeling commands Implicit from Body, Implicit Combine, Implicit Shell,
//! Implicit Offset and Implicit to Mesh (Design > Solid > Modify) are generic dialogs
//! registered in `amg_features::implicit`; their pictograms are `cmd/implicit-*.svg` in
//! [`crate::icons::cmd::FEATURE_SET`]. Their slow steps run in the dialog's preview job (busy
//! spinner after the grace) and in the recompute job.
//!
//! IMP-15: the Volumetric Lattice (`implicit.lattice`, Design > Solid > Create,
//! `cmd/implicit-lattice.svg`) is a generic dialog too: its cell gallery is a pair of icon rows
//! whose pictograms are generated from the cell geometry (`amg_features::implicit::
//! cell_pictogram`) and registered by the generic dialog like every option icon; rows of more
//! than [`crate::widgets::MAX_ROW_BUTTONS`] options wrap into balanced rows. Its preview is
//! ray-marched (IMP-05) while the body is prepared and baked in the preview job (busy spinner
//! after the grace); the live guides draw one lattice cell in the lattice frame and the dialog
//! notes list the cell count and the minimum-feature warnings. Lattice bodies are displayed
//! from the shared mesh cache without decimation.
//!
//! IMP-10: Automated Modeling (`implicit.connect`, Design > Solid > Create,
//! `cmd/implicit-connect.svg`) is a generic dialog too (connect faces, obstacle bodies,
//! clearance, tube diameter, smoothness, cover faces). Preparing the face bodies, the
//! free-space grid and the tube routing run in the dialog's preview job (busy spinner after
//! the grace) and in the recompute job; the result is an implicit body, ray-marched while
//! edited and meshed for display in the "Display body" job.

use amg_core::{Aabb3, Cancelled, Point3};
use amg_doc::BodyGeom;
use amg_features::implicit::{MeshPurpose, cached_mesh};
use amg_jobs::JobCtx;
use amg_render::MeshData;

use crate::module::{Registrar, UiModule};
use crate::scene::{BodyTessellator, DisplayMesh, DisplayQuality, TessellateError};

pub mod prefs;
pub mod preview;

inventory::submit! { UiModule { id: "implicit", register } }

/// Registers the implicit body tessellator and the ray-march preview layer (IMP-05).
pub fn register(r: &mut Registrar<'_>) {
    r.tessellator(ImplicitTessellator);
    // UI-11: the display quality of implicit bodies is a preference.
    r.prefs_page(prefs::PAGE);
    r.doc_layer(crate::layer::DocLayerDef {
        id: "implicit.raymarch",
        create: || Box::new(preview::RayMarchLayer::default()),
    });
}

/// Display cell size of a quality: the export cell (Preview 0.4, Normal 0.2, Fine 0.1 mm),
/// kept between `longest side / max` and `longest side / min` cells so that tiny bodies still
/// get a shape and large ones stay interactive.
///
/// | Quality | Base cell | Cells on the longest side |
/// |---|---|---|
/// | Preview | 0.4 mm | 32 ..= 96 |
/// | Normal | 0.2 mm | 64 ..= 192 |
/// | Fine | 0.1 mm | 128 ..= 384 |
///
/// An empty or non-finite box gives the base cell.
pub fn display_cell_size(bounds: Aabb3, quality: DisplayQuality) -> f64 {
    let (base, min_cells, max_cells) = match quality {
        DisplayQuality::Preview => (0.4, 32.0, 96.0),
        DisplayQuality::Normal => (0.2, 64.0, 192.0),
        DisplayQuality::Fine => (0.1, 128.0, 384.0),
    };
    if bounds.is_empty() {
        return base;
    }
    let s = bounds.size();
    let longest = s.x.max(s.y).max(s.z);
    if !(longest.is_finite() && longest > 0.0) {
        return base;
    }
    f64::clamp(base, longest / max_cells, longest / min_cells)
}

/// Implicit bodies: the cached dual-contouring mesh at [`display_cell_size`], flat shaded,
/// rebased to the centre of its bounds (RTE, S10 note §3). Closed by construction (IMP-04),
/// so the section caps apply. No edges: an implicit body has no topology.
#[derive(Debug, Default)]
pub struct ImplicitTessellator;

impl BodyTessellator for ImplicitTessellator {
    fn handles(&self, geom: &BodyGeom) -> bool {
        matches!(geom, BodyGeom::Implicit(_))
    }

    fn depends_on_quality(&self) -> bool {
        true
    }

    fn quality_key(&self) -> Option<&'static str> {
        Some(prefs::QUALITY_KEY)
    }

    fn tessellate(
        &self,
        geom: &BodyGeom,
        quality: DisplayQuality,
        ctx: &JobCtx,
    ) -> Result<DisplayMesh, TessellateError> {
        let BodyGeom::Implicit(g) = geom else {
            return Err(TessellateError::Failed("not an implicit body".into()));
        };
        // IMP-05: previews are ray-marched while the ray march is available, so a dialog
        // preview is not also meshed (the `implicit.raymarch` layer also draws any implicit
        // body whose display mesh is empty).
        if quality == DisplayQuality::Preview && preview::raymarch_live() {
            return Ok(DisplayMesh {
                data: MeshData {
                    origin: Point3::ZERO,
                    positions: Vec::new(),
                    normals: Vec::new(),
                    indices: Vec::new(),
                    closed: false,
                },
                face_ranges: Vec::new(),
            });
        }
        let cell = display_cell_size(g.bounds(), quality);
        let mesh = cached_mesh(g, cell, MeshPurpose::Display, ctx).map_err(|e| {
            if amg_core::Diagnostic::is_cancelled(&e) {
                TessellateError::Cancelled(Cancelled)
            } else {
                TessellateError::Failed(e.to_string())
            }
        })?;
        ctx.checkpoint()?;
        let bounds = mesh.aabb();
        let origin = if bounds.is_empty() {
            Point3::ZERO
        } else {
            bounds.center()
        };
        let b = mesh.render_buffers(origin, false);
        Ok(DisplayMesh {
            data: MeshData {
                origin: b.origin,
                positions: b.positions,
                normals: b.normals,
                indices: b.indices,
                closed: !mesh.tris.is_empty(),
            },
            face_ranges: Vec::new(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube(side: f64) -> Aabb3 {
        Aabb3::new(Point3::ZERO, Point3::splat(side))
    }

    #[test]
    fn display_cell_is_the_base_cell_within_the_cell_count_limits() {
        // 20 mm: base cells (50 / 100 / 200 across).
        assert!((display_cell_size(cube(20.0), DisplayQuality::Preview) - 0.4).abs() < 1e-12);
        assert!((display_cell_size(cube(20.0), DisplayQuality::Normal) - 0.2).abs() < 1e-12);
        assert!((display_cell_size(cube(20.0), DisplayQuality::Fine) - 0.1).abs() < 1e-12);
        // 1 m: capped at 96 / 192 / 384 cells.
        let big = Aabb3::new(Point3::ZERO, Point3::new(1000.0, 10.0, 10.0));
        assert!((display_cell_size(big, DisplayQuality::Normal) - 1000.0 / 192.0).abs() < 1e-9);
        // 2 mm: at least 32 / 64 / 128 cells.
        assert!((display_cell_size(cube(2.0), DisplayQuality::Preview) - 2.0 / 32.0).abs() < 1e-12);
        assert!((display_cell_size(cube(2.0), DisplayQuality::Fine) - 2.0 / 128.0).abs() < 1e-12);
        // Empty or infinite: the base cell.
        assert!((display_cell_size(Aabb3::EMPTY, DisplayQuality::Normal) - 0.2).abs() < 1e-12);
        let inf = Aabb3::new(Point3::ZERO, Point3::new(f64::INFINITY, 1.0, 1.0));
        assert!((display_cell_size(inf, DisplayQuality::Normal) - 0.2).abs() < 1e-12);
    }
}
