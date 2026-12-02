//! `implicit.to_mesh`: an implicit body as a mesh body (IMP-08, "Convert to Mesh").
//!
//! IMP-04's dual contouring (`amg_implicit::to_mesh`) at `cell_size`, with QEF placement of
//! sharp features when `sharp_features` is on, then (with `decimate`, the default) MESH-07
//! decimation to half a cell (the `MeshOpts::new` defaults, as export uses). Without
//! `decimate` the raw dual-contouring mesh is kept (more triangles, closer to the field); bodies
//! with a lattice are always meshed raw (IMP-15: decimation barely reduces a lattice). The
//! output is closed, oriented and manifold (watertight); a MESH-17 fallback or remaining self-intersections are health warnings.
//! Meshing is the slow step: it runs in the recompute job with progress and cancellation.

use std::sync::Arc;

use amg_core::Dimension;
use amg_doc::{
    BodyChange, BodyChangeKind, BodyGeom, BodyId, Dependency, Expr, ExprSrc, Feature, FeatureError,
    FeatureOutput, RecomputeCtx,
};
use amg_implicit::{MeshFallback, MeshOpts};
use serde::{Deserialize, Serialize};

use super::base::input_graph;
use super::from_body::warning;
use super::{ImplicitFeatureError, OutputMode};

/// Most cells along the longest side of the body's bounds (memory guard).
pub const MAX_MESH_CELLS: f64 = 4096.0;

/// Meshes an implicit body (the S08 `ImplicitToMeshFeature`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImplicitToMeshFeature {
    /// The implicit body.
    /// `None` while unpicked: the dialog builds and validates, `compute` reports it.
    pub body: Option<BodyId>,
    /// Sampling cell size, mm (the mesh deviates by a fraction of it).
    pub cell_size: Expr,
    /// Keep sharp edges and corners (QEF vertex placement).
    pub sharp_features: bool,
    /// Reduce the triangle count (MESH-07 decimation within half a cell; default on). IMP-08
    /// addition to the S08 struct.
    #[serde(default = "default_true")]
    pub decimate: bool,
    /// Replace the body (default) or create a new mesh body.
    #[serde(default)]
    pub output: OutputMode,
}

fn default_true() -> bool {
    true
}

impl ImplicitToMeshFeature {
    /// Meshes `body` at `cell_size` (a length expression) with sharp features, replacing it.
    pub fn new(body: BodyId, cell_size: &str) -> ImplicitToMeshFeature {
        ImplicitToMeshFeature {
            body: Some(body),
            cell_size: Expr::Inline(ExprSrc(cell_size.to_owned())),
            sharp_features: true,
            decimate: true,
            output: OutputMode::Replace,
        }
    }
}

impl Feature for ImplicitToMeshFeature {
    fn inputs(&self) -> Vec<Dependency> {
        self.body
            .into_iter()
            .map(Dependency::Body)
            .collect::<Vec<_>>()
    }

    fn exprs(&self) -> Vec<&Expr> {
        vec![&self.cell_size]
    }

    fn exprs_mut(&mut self) -> Vec<(&mut Expr, Dimension)> {
        vec![(&mut self.cell_size, Dimension::LENGTH)]
    }

    fn compute(&self, ctx: &mut RecomputeCtx<'_>) -> Result<FeatureOutput, FeatureError> {
        let body = super::operand::picked(self.body, "body", "select an implicit body")?;
        let g = input_graph(ctx, body)?;
        let cell = ctx.eval_length(&self.cell_size)?;
        if !(cell.is_finite() && cell > 0.0) {
            return Err(FeatureError::InvalidValue {
                field: "cell_size",
                msg: format!("must be a length greater than zero, got {cell} mm"),
            });
        }
        let mut out = FeatureOutput::default();
        let bounds = g.bounds();
        let mesh = if bounds.is_empty() {
            out.warnings.push(warning(
                "the implicit body is empty; the mesh is empty".to_owned(),
            ));
            amg_mesh::IndexedMesh::default()
        } else {
            let s = bounds.size();
            let longest = s.x.max(s.y).max(s.z);
            if longest / cell > MAX_MESH_CELLS {
                return Err(FeatureError::InvalidValue {
                    field: "cell_size",
                    msg: format!(
                        "{cell} mm gives {:.0} cells across this {longest:.1} mm body (at most \
                         {MAX_MESH_CELLS}); use at least {:.3} mm",
                        longest / cell,
                        longest / MAX_MESH_CELLS
                    ),
                });
            }
            let mut opts = MeshOpts::new(cell);
            opts.sharp_features = self.sharp_features;
            // Lattices are meshed raw (IMP-15): decimation barely reduces them and costs ~8x the
            // meshing time (R3: 6.47 M triangles either way, 80 s more).
            if !self.decimate || super::export::has_lattice(&g) {
                opts.decimate_tolerance = None;
            }
            ctx.progress(0.0, "mesh implicit body");
            let job_out = match ctx.job() {
                Some(job) => amg_implicit::to_mesh(&g, &opts, None, job),
                None => amg_implicit::to_mesh(&g, &opts, None, &amg_jobs::JobCtx::detached()),
            };
            let (mesh, report) = job_out.map_err(ImplicitFeatureError::from)?;
            match &report.fallback {
                None => {}
                Some(MeshFallback::NonManifold { edges }) => out.warnings.push(warning(format!(
                    "dual contouring gave {edges} non-manifold edges; the mesh was extracted \
                     with marching tetrahedra instead"
                ))),
                Some(MeshFallback::NotClosed { boundary_edges }) => {
                    out.warnings.push(warning(format!(
                        "dual contouring left {boundary_edges} open edges; the mesh was \
                         extracted with marching tetrahedra instead"
                    )));
                }
                Some(other) => out.warnings.push(warning(format!(
                    "the mesh was extracted with marching tetrahedra instead ({other:?})"
                ))),
            }
            if report.self_intersections > 0 {
                out.warnings.push(warning(format!(
                    "{} intersecting triangle pairs remain; use a smaller cell size",
                    report.self_intersections
                )));
            }
            if mesh.face_count() == 0 {
                out.warnings.push(warning(
                    "the mesh is empty (nothing inside the body)".to_owned(),
                ));
            }
            mesh
        };
        let geom = BodyGeom::Mesh(Arc::new(mesh));
        out.bodies.push(match self.output {
            OutputMode::Replace => BodyChange {
                id: body,
                change: BodyChangeKind::Modified { geom, naming: None },
            },
            OutputMode::NewBody => BodyChange {
                id: ctx.new_body_id(0),
                change: BodyChangeKind::Created { geom, naming: None },
            },
        });
        Ok(out)
    }
}

amg_doc::register_feature!(ImplicitToMeshFeature, "implicit.to_mesh", version = 1);
