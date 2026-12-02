//! Any body as an implicit operand (IMP-08, QUESTIONS #63): an implicit body is used as it is;
//! a mesh body enters as a `MeshSdf` node (exact narrow-band signed distance); a solid body
//! is tessellated first (BREP-08, export quality, welded) and then enters the same way. The
//! result of an implicit feature on such an operand stays implicit: nothing is meshed for the
//! output until `implicit.to_mesh` or export.

use std::sync::{Arc, OnceLock};

use amg_core::Aabb3;
use amg_doc::{BodyGeom, BodyId, FeatureError, RecomputeCtx};
use amg_implicit::{GraphBuilder, MeshSdf, Node, SdfGraph};
use amg_mesh::{BvhOpts, IndexedMesh, MeshSpatial};

use super::ImplicitFeatureError;

/// The distance band of a mesh operand.
#[derive(Copy, Clone, Debug, PartialEq)]
pub enum Band {
    /// [`auto_band`] of the mesh, at least `min` mm.
    Auto {
        /// Smallest band the caller needs (offset distance, shell thickness, blend radius).
        min: f64,
    },
    /// This band, mm.
    Fixed(f64),
}

/// Smallest automatic band, mm.
pub const MIN_AUTO_BAND: f64 = 5.0;

/// The automatic distance band of a mesh with bounding box `b`: a quarter of its diagonal, at
/// least [`MIN_AUTO_BAND`] mm. Offsets, shells and blends up to that distance are exact;
/// beyond it the distance is clamped (the field stays a valid 1-Lipschitz bound).
pub fn auto_band(b: &Aabb3) -> f64 {
    let d = b.diagonal();
    if d.is_finite() {
        (0.25 * d).max(MIN_AUTO_BAND)
    } else {
        MIN_AUTO_BAND
    }
}

/// What an operand was before it became a graph.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum OperandSource {
    /// An implicit body (its own graph).
    Implicit,
    /// A mesh body (`MeshSdf`).
    Mesh,
    /// A solid body, tessellated (`MeshSdf`).
    Solid,
}

/// A body as an implicit graph.
#[derive(Clone, Debug)]
pub struct Operand {
    /// The graph (the body's own for an implicit body).
    pub graph: Arc<SdfGraph>,
    /// What the body was.
    pub source: OperandSource,
    /// Problems worth a warning (an open or inside-out mesh).
    pub notes: Vec<String>,
}

/// The process-wide B-rep kernel used to tessellate solid operands.
fn kernel() -> &'static amg_brep::OcctKernel {
    static KERNEL: OnceLock<amg_brep::OcctKernel> = OnceLock::new();
    KERNEL.get_or_init(|| amg_brep::OcctKernel::new(amg_brep::KernelConfig::default()))
}

fn with_job<T>(ctx: &RecomputeCtx<'_>, f: impl FnOnce(&amg_jobs::JobCtx) -> T) -> T {
    match ctx.job() {
        Some(job) => f(job),
        None => f(&amg_jobs::JobCtx::detached()),
    }
}

/// The welded tessellation of a solid (BREP-08, export quality).
fn tessellate(
    ctx: &RecomputeCtx<'_>,
    shape: &amg_doc::stub::Shape,
) -> Result<IndexedMesh, FeatureError> {
    use amg_brep::BrepKernel;
    let Some(brep) = shape.brep() else {
        return Err(ImplicitFeatureError::Tessellation(
            "the solid has no B-rep geometry to tessellate".to_owned(),
        )
        .into());
    };
    let tess = with_job(ctx, |job| {
        kernel().tessellate(brep, &amg_brep::TessQuality::export(), job)
    })
    .map_err(|e| match e {
        amg_brep::KernelError::Cancelled => FeatureError::Cancelled,
        other => ImplicitFeatureError::Tessellation(other.to_string()).into(),
    })?;
    let (positions, tris, _faces) = tess.to_indexed_parts();
    IndexedMesh::new(positions, tris)
        .map_err(|e| ImplicitFeatureError::Implicit(amg_implicit::ImplicitError::Mesh(e)).into())
}

/// The graph of a mesh: one `MeshSdf` node over its spatial index. An inside-out mesh
/// (negative signed volume) is flipped first; an open mesh is kept (the winding number
/// decides the inside) and noted.
///
/// # Errors
/// An empty mesh; BVH errors; cancellation.
pub fn mesh_graph(
    mesh: &Arc<IndexedMesh>,
    band: Band,
    job: &amg_jobs::JobCtx,
) -> Result<(SdfGraph, Vec<String>), ImplicitFeatureError> {
    let mut notes = Vec::new();
    if mesh.face_count() == 0 {
        return Err(ImplicitFeatureError::UnsupportedInput);
    }
    let input = if mesh.signed_volume() < 0.0 {
        notes.push("the mesh was inside out; its normals were reversed".to_owned());
        Arc::new(crate::mesh::reverse_normals(mesh, None))
    } else {
        Arc::clone(mesh)
    };
    let band = match band {
        Band::Fixed(b) => b,
        Band::Auto { min } => auto_band(&input.aabb()).max(min),
    };
    let spatial = MeshSpatial::build(input, &BvhOpts::default(), &job.sub(0.0, 0.6))
        .map_err(amg_implicit::ImplicitError::Mesh)?;
    spatial
        .prepare_winding(&job.sub(0.6, 1.0))
        .map_err(amg_implicit::ImplicitError::Mesh)?;
    let sdf = MeshSdf::new(Arc::new(spatial), band);
    if !sdf.is_closed() {
        notes
            .push("the mesh is not closed; its inside is decided by the winding number".to_owned());
    }
    let mut b = GraphBuilder::new();
    let root = b.add(Node::MeshSdf(Arc::new(sdf)))?;
    Ok((b.finish(root)?, notes))
}

/// `body` (as it is just before the feature) as an implicit operand.
///
/// # Errors
/// `MissingInput`; [`ImplicitFeatureError::UnsupportedInput`] for a Form body or an empty
/// mesh; tessellation failures; cancellation.
pub fn operand_graph(
    ctx: &RecomputeCtx<'_>,
    body: BodyId,
    band: Band,
) -> Result<Operand, FeatureError> {
    let (mesh, source) = match ctx.body(body)? {
        BodyGeom::Implicit(g) => {
            return Ok(Operand {
                graph: Arc::clone(g),
                source: OperandSource::Implicit,
                notes: Vec::new(),
            });
        }
        BodyGeom::Mesh(m) => (Arc::clone(m), OperandSource::Mesh),
        BodyGeom::Solid(shape) => {
            ctx.progress(0.0, "tessellate solid");
            (Arc::new(tessellate(ctx, shape)?), OperandSource::Solid)
        }
        _ => return Err(ImplicitFeatureError::UnsupportedInput.into()),
    };
    ctx.check_cancelled()?;
    ctx.progress(0.1, "build distance field");
    let (graph, notes) = with_job(ctx, |job| mesh_graph(&mesh, band, job))?;
    Ok(Operand {
        graph: Arc::new(graph),
        source,
        notes,
    })
}

/// The smallest distance band of the mesh nodes of `g` (`None` without mesh nodes): offsets,
/// shells and blends beyond it are not exact.
pub fn mesh_band(g: &SdfGraph) -> Option<f64> {
    g.nodes()
        .iter()
        .filter_map(|n| match n {
            Node::MeshSdf(m) => Some(m.band()),
            _ => None,
        })
        .reduce(f64::min)
}

/// The picked body of a feature, or an input error on `field` (an unpicked body builds and
/// validates so the dialog can open; OK stays off until it is picked).
pub(super) fn picked(
    body: Option<BodyId>,
    field: &'static str,
    msg: &str,
) -> Result<BodyId, FeatureError> {
    body.ok_or_else(|| FeatureError::InvalidValue {
        field,
        msg: msg.to_owned(),
    })
}
