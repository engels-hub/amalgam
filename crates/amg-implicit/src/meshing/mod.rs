//! Meshing an [`SdfGraph`] (IMP-04, design note §6): [`to_mesh`].
//!
//! 1. [`sample`] the graph over the bounds (GPU or CPU, band one cell).
//! 2. Dual contouring with one vertex per marching-cubes patch (Nielson's DMC / MDC): QEF
//!    vertices biased to the mass point and clamped into their cell, edge crossings refined
//!    on the f64 tape. The marching-cubes face rule is fixed per face, so the surface is
//!    closed; samples beyond the bounds count as outside, which caps a cut surface.
//!    A cell whose single patch passes an ambiguous face twice pinches the dual edge to the
//!    neighbour that does the same; such faces switch to the other ambiguity rule (both
//!    cells, so the surface stays closed), repeated while a switch creates a new pinch.
//! 3. MESH-02 [`analyze`]: if the mesh is still not closed, manifold and oriented, the
//!    extraction reruns with MESH-17 marching tetrahedra, which is always manifold, and
//!    [`MeshReport::fallback`] says why.
//! 4. MESH-19 [`self_intersections`]: the vertices of intersecting triangles move to their
//!    mass points once; the remaining count is reported, never hidden.
//! 5. Optional MESH-07 decimation to a tolerance (IMP-17): [`decimate_chunked`] in parallel
//!    chunks of [`DECIMATE_CHUNK_CELLS`] cells. Every collapse must keep its vertex inside
//!    the bounds and the field within [`DECIMATE_POINT_FRACTION`] of the tolerance at the
//!    moved vertex, the edge midpoints around it and the centroids of its faces (MESH-07's
//!    own bound is an RMS per collapse and accumulates: on thin lattice walls single
//!    vertices ended up 5 tolerances off). Faces that still intersect after step 4 are
//!    kept; a chunk whose decimated faces intersect anything is redone at a quarter of the
//!    tolerance, then kept raw, so no intersecting pair is added. The result is kept if it
//!    is still watertight (it always was in the tests), else the raw mesh.
//!
//! Every step is deterministic, so the output is identical for any thread count (for the
//! CPU backend; the GPU's f32 samples can differ in the last bits).

mod dc;
mod qef;
mod table;

use std::sync::Arc;
use std::time::Instant;

use amg_core::{Aabb3, Point3, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::iso::{IsoOpts, extract_isosurface};
use amg_mesh::{
    AnalysisReport, AnalyzeOpts, BvhOpts, ChunkedDecimateOpts, CollapseFilter, DecimateOpts,
    DecimateTarget, IndexedMesh, MeshSpatial, SelfIntersectOpts, analyze, decimate_chunked,
    self_intersections,
};

use crate::eval::{GpuEvaluator, SampleRequest, sample};
use crate::{Backend, ImplicitError, ImplicitResult, SdfGraph};

pub use dc::SECANT_STEPS;

/// Largest number of cells per axis (the MESH-17 lattice limit).
const MAX_CELLS: f64 = (1u32 << 20) as f64;

/// Edge of the decimation chunks in cells (IMP-17; MESH-10 uses the same 32): a few thousand
/// to a few tens of thousands of raw triangles per chunk, so the chunks are many and the
/// undecimated seam bands narrow.
pub const DECIMATE_CHUNK_CELLS: f64 = 32.0;

/// Fraction of the decimation tolerance the field may reach at the points each collapse
/// tests (moved vertex, edge midpoints, face centroids). The rest is the margin for the
/// points between them: at the full tolerance the decimated r = 10 sphere at 0.5 mm cells
/// was 0.27 mm off (two-sided, dense sampling) for a 0.25 mm tolerance.
pub const DECIMATE_POINT_FRACTION: f64 = 0.5;

/// Options of [`to_mesh`].
#[derive(Clone, Debug, PartialEq)]
pub struct MeshOpts {
    /// Cell edge, mm.
    pub cell_size: f64,
    /// Region to mesh; the surface is capped where it leaves it. Default (`None`): the graph
    /// bounds grown by 2 cells. Sample `(0, 0, 0)` is the minimum corner.
    pub bounds: Option<Aabb3>,
    /// QEF vertex placement, which keeps sharp edges and corners (default `true`); `false`
    /// places every vertex at its mass point.
    pub sharp_features: bool,
    /// MESH-07 decimation afterwards, to this error in mm (default `Some(0.5 × cell_size)`);
    /// `None` keeps the raw mesh.
    pub decimate_tolerance: Option<f64>,
    /// Where the sampling runs.
    pub backend: Backend,
}

impl MeshOpts {
    /// Defaults for `cell_size`: graph bounds + 2 cells, sharp features, decimation to half a
    /// cell, [`Backend::Auto`].
    pub fn new(cell_size: f64) -> Self {
        Self {
            cell_size,
            bounds: None,
            sharp_features: true,
            decimate_tolerance: Some(0.5 * cell_size),
            backend: Backend::Auto,
        }
    }
}

/// Why the dual-contouring mesh was replaced by the MESH-17 extraction.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum MeshFallback {
    /// Edges with more than two faces, or pinched vertices (their sum).
    NonManifold {
        /// Non-manifold edges plus non-manifold vertices.
        edges: usize,
    },
    /// Edges with a single face.
    NotClosed {
        /// Boundary edges.
        boundary_edges: usize,
    },
    /// Edges whose two faces traverse it in the same direction.
    NotOriented {
        /// Orientation conflicts.
        conflicts: usize,
    },
}

/// What [`to_mesh`] did.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshReport {
    /// Bricks sampled (8³ cells each).
    pub bricks: usize,
    /// Output triangles.
    pub triangles: usize,
    /// Set when the MESH-17 extraction replaced the dual-contouring mesh.
    pub fallback: Option<MeshFallback>,
    /// Intersecting triangle pairs left in the output (MESH-19, exact).
    pub self_intersections: usize,
    /// Wall time, s.
    pub seconds: f64,
    /// Self-intersecting pairs of the raw extraction, before the relaxation.
    pub self_intersections_raw: usize,
    /// Faces before decimation.
    pub faces_before_decimation: usize,
    /// Tolerance of the accepted decimation; `None` when the raw mesh was kept.
    pub decimated_to: Option<f64>,
    /// Decimation chunks kept raw because their decimated faces intersected (IMP-17).
    pub decimation_reverted_chunks: usize,
    /// Wall time of the decimation step, s (0 without decimation).
    pub decimation_seconds: f64,
    /// Ambiguous faces whose marching-cubes rule was flipped to avoid a pinch (see the
    /// module docs).
    pub flipped_faces: usize,
}

/// Meshes `g`. The result is always closed, oriented (normals outward) and manifold;
/// possibly empty or multi-shell.
///
/// Blocks until done: job threads only.
///
/// # Errors
/// [`ImplicitError::InvalidValue`] for a cell size that is not finite and positive, bounds
/// that are not finite, empty or thinner than one cell, more than 2²⁰ cells per axis, or a
/// negative or non-finite decimation tolerance. Sampling errors from [`sample`] (for
/// [`Backend::Gpu`]), [`ImplicitError::Mesh`] from the mesh steps, and
/// [`ImplicitError::Cancelled`].
pub fn to_mesh(
    g: &SdfGraph,
    opts: &MeshOpts,
    gpu: Option<&GpuEvaluator>,
    ctx: &JobCtx,
) -> ImplicitResult<(IndexedMesh, MeshReport)> {
    run(g, opts, gpu, ctx, None)
}

/// [`to_mesh`]; `force` replaces the check's verdict (tests of the fallback path).
fn run(
    g: &SdfGraph,
    opts: &MeshOpts,
    gpu: Option<&GpuEvaluator>,
    ctx: &JobCtx,
    force: Option<MeshFallback>,
) -> ImplicitResult<(IndexedMesh, MeshReport)> {
    let t0 = Instant::now();
    let bad = |field: &'static str, msg: &str| ImplicitError::InvalidValue {
        field,
        msg: msg.to_owned(),
    };
    let h = opts.cell_size;
    if !(h.is_finite() && h > 0.0) {
        return Err(bad("cell_size", "must be finite and positive"));
    }
    if opts
        .decimate_tolerance
        .is_some_and(|t| !(t.is_finite() && t >= 0.0))
    {
        return Err(bad("decimate_tolerance", "must be finite and not negative"));
    }
    let mut report = MeshReport {
        bricks: 0,
        triangles: 0,
        fallback: None,
        self_intersections: 0,
        seconds: 0.0,
        self_intersections_raw: 0,
        faces_before_decimation: 0,
        decimated_to: None,
        decimation_reverted_chunks: 0,
        decimation_seconds: 0.0,
        flipped_faces: 0,
    };
    let empty = |mut report: MeshReport| -> ImplicitResult<(IndexedMesh, MeshReport)> {
        report.seconds = t0.elapsed().as_secs_f64();
        Ok((IndexedMesh::new(Vec::new(), Vec::new())?, report))
    };
    let bounds = match opts.bounds {
        Some(b) => {
            if !(b.min.is_finite() && b.max.is_finite() && b.min.cmple(b.max).all()) {
                return Err(bad("bounds", "must be finite and not empty"));
            }
            b
        }
        None => {
            let gb = g.bounds();
            if gb.is_empty() {
                return empty(report);
            }
            if !(gb.min.is_finite() && gb.max.is_finite()) {
                return Err(ImplicitError::Unbounded);
            }
            Aabb3::new(gb.min - Vec3::splat(2.0 * h), gb.max + Vec3::splat(2.0 * h))
        }
    };
    let size = bounds.size();
    let mut n = [0i32; 3];
    for k in 0..3 {
        let c = (size[k] / h + 1e-9).floor();
        if c > MAX_CELLS {
            return Err(bad("bounds", "more than 2^20 cells along an axis"));
        }
        if c < 1.0 {
            return Err(bad(
                "bounds",
                "must span at least one cell along every axis",
            ));
        }
        n[k] = c as i32;
    }
    let domain = dc::domain_box(bounds.min, h, n);
    let req = SampleRequest {
        bounds: domain,
        cell_size: h,
        band: h,
    };
    let bricks = sample(g, &req, opts.backend, gpu, &ctx.sub(0.0, 0.4))?;
    report.bricks = bricks.brick_count();
    let raw = dc::extract(g, &bricks, n, opts.sharp_features, &ctx.sub(0.4, 0.65))?;
    drop(bricks);
    report.flipped_faces = raw.pinches.0;
    if raw.mesh.tris.is_empty() && raw.missing == 0 {
        return empty(report);
    }

    // ── check, fallback ──
    let check_opts = AnalyzeOpts {
        unwelded_tolerance: 0.0,
        ..AnalyzeOpts::default()
    };
    let rep = analyze(&raw.mesh, &check_opts, ctx)?;
    report.fallback = force.or_else(|| fallback_reason(&rep));
    let (mesh, mass) = if report.fallback.is_none() {
        (raw.mesh, Some(raw.mass))
    } else {
        drop(raw);
        let iso = IsoOpts {
            bounds: domain,
            cell_size: h,
            iso: 0.0,
            block_cells: 16,
            project_steps: 2,
        };
        (extract_isosurface(g, &iso, &ctx.sub(0.65, 0.75))?, None)
    };
    ctx.progress(0.75);

    // ── self-intersections ──
    let (mut mesh, mut pairs) = count_self_intersections(mesh, ctx)?;
    report.self_intersections_raw = pairs.len();
    if let (false, Some(mass)) = (pairs.is_empty(), mass) {
        let mut moved = vec![false; mesh.positions.len()];
        for pair in &pairs {
            for f in pair {
                for &v in &mesh.tris[f.0 as usize] {
                    moved[v as usize] = true;
                }
            }
        }
        for (i, m) in moved.iter().enumerate() {
            if *m {
                mesh.positions[i] = mass[i];
            }
        }
        (mesh, pairs) = count_self_intersections(mesh, ctx)?;
    }
    let mut si = pairs.len();
    ctx.progress(0.85);

    // ── decimation ──
    report.faces_before_decimation = mesh.tris.len();
    if let Some(tol) = opts.decimate_tolerance.filter(|&t| t > 0.0) {
        ctx.checkpoint()?;
        let td = Instant::now();
        let filter = LevelSetBound {
            g,
            domain,
            slack: 1e-6 * h,
            tol: DECIMATE_POINT_FRACTION * tol,
        };
        // Faces that still intersect stay as they are, so a chunk is only redone for
        // intersections the decimation made.
        let mut keep = vec![false; mesh.tris.len()];
        for f in pairs.iter().flatten() {
            keep[f.0 as usize] = true;
        }
        let dopts = ChunkedDecimateOpts::new(
            DecimateOpts {
                target: DecimateTarget::MaxError(DECIMATE_POINT_FRACTION * tol),
                preserve_group_borders: false,
                preserve_attributes: false,
                protected_faces: (!pairs.is_empty()).then_some(keep),
                ..DecimateOpts::default()
            },
            DECIMATE_CHUNK_CELLS * h,
        );
        let (dm, drep) = decimate_chunked(&mesh, &dopts, Some(&filter), &ctx.sub(0.85, 0.98))?;
        let a = analyze(&dm, &check_opts, ctx)?;
        if a.is_watertight() && !a.is_inverted {
            mesh = dm;
            si = drep.self_intersections.unwrap_or(si);
            report.decimated_to = Some(tol);
            report.decimation_reverted_chunks = drep.reverted_chunks;
        }
        report.decimation_seconds = td.elapsed().as_secs_f64();
    }
    report.self_intersections = si;
    report.triangles = mesh.tris.len();
    report.seconds = t0.elapsed().as_secs_f64();
    ctx.progress(1.0);
    Ok((mesh, report))
}

/// The [`CollapseFilter`] of the decimation: the moved vertex stays inside `domain`, and `|f|`
/// stays within `tol` at it, at the midpoints of the edges from it and at the centroids of
/// its faces. Points on the caps (within `slack` of a face of `domain`, where the surface is
/// the bounds, not the level set) are not tested. For an exact SDF `|f|` is the distance to
/// the surface; for blends and other distance bounds it can be smaller.
struct LevelSetBound<'a> {
    g: &'a SdfGraph,
    domain: Aabb3,
    slack: f64,
    tol: f64,
}

impl LevelSetBound<'_> {
    fn near(&self, p: Point3) -> bool {
        let d = &self.domain;
        let on_cap = (0..3).any(|k| {
            (p[k] - d.min[k]).abs() <= self.slack || (d.max[k] - p[k]).abs() <= self.slack
        });
        on_cap || self.g.eval(p).abs() <= self.tol
    }
}

impl CollapseFilter for LevelSetBound<'_> {
    fn accept(&self, p: Point3, ring: &[[Point3; 3]]) -> bool {
        let d = &self.domain;
        if !(p.cmpge(d.min).all() && p.cmple(d.max).all()) || !self.near(p) {
            return false;
        }
        // Each edge from `p` is the first edge of one ring face (the ring is closed); the
        // edges away from `p` and their faces' other points do not change.
        ring.iter()
            .all(|t| self.near((t[0] + t[1]) * 0.5) && self.near((t[0] + t[1] + t[2]) / 3.0))
    }
}

/// The first failed MESH-02 property, or `None` for a watertight mesh.
fn fallback_reason(r: &AnalysisReport) -> Option<MeshFallback> {
    if !r.is_manifold {
        Some(MeshFallback::NonManifold {
            edges: r.non_manifold_edges.len() + r.non_manifold_vertices.len(),
        })
    } else if !r.is_closed {
        Some(MeshFallback::NotClosed {
            boundary_edges: r.boundary_edges,
        })
    } else if !r.is_oriented || r.is_inverted {
        Some(MeshFallback::NotOriented {
            conflicts: r.orientation_conflicts,
        })
    } else {
        None
    }
}

/// MESH-19 pairs of `m`; gives the mesh back.
fn count_self_intersections(
    m: IndexedMesh,
    ctx: &JobCtx,
) -> ImplicitResult<(IndexedMesh, Vec<[amg_mesh::FaceId; 2]>)> {
    if m.tris.is_empty() {
        return Ok((m, Vec::new()));
    }
    let spatial = MeshSpatial::build(Arc::new(m), &BvhOpts::default(), ctx)?;
    let pairs = self_intersections(&spatial, &SelfIntersectOpts::default(), ctx)?;
    let arc = Arc::clone(spatial.mesh());
    drop(spatial);
    let m = Arc::try_unwrap(arc).unwrap_or_else(|a| (*a).clone());
    Ok((m, pairs))
}

#[cfg(test)]
mod tests {
    use amg_core::Point3;

    use super::*;
    use crate::{GraphBuilder, Node, Primitive};

    fn sphere() -> SdfGraph {
        let mut b = GraphBuilder::new();
        let id = b
            .add(Node::Prim(Primitive::Sphere { r: 5.0 }))
            .expect("node");
        b.finish(id).expect("bounded")
    }

    #[test]
    fn fallback_path_gives_a_watertight_mesh_and_says_why() {
        let g = sphere();
        let opts = MeshOpts {
            backend: Backend::Cpu,
            ..MeshOpts::new(0.5)
        };
        let why = MeshFallback::NonManifold { edges: 1 };
        let (m, rep) = run(&g, &opts, None, &JobCtx::detached(), Some(why.clone())).expect("mesh");
        assert_eq!(rep.fallback, Some(why));
        let a = analyze(&m, &AnalyzeOpts::default(), &JobCtx::detached()).expect("analyze");
        assert!(a.is_watertight() && !a.is_inverted);
        let v = a.volume.expect("closed");
        let exact = 4.0 / 3.0 * std::f64::consts::PI * 125.0;
        assert!((v - exact).abs() < 0.03 * exact, "{v} vs {exact}");
        assert_eq!(rep.triangles, m.tris.len());
    }

    #[test]
    fn fallback_reasons_follow_the_mesh02_report() {
        let ctx = JobCtx::detached();
        let p = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
        // One triangle: open.
        let open = IndexedMesh::new(
            vec![p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(0.0, 1.0, 0.0)],
            vec![[0, 1, 2]],
        )
        .expect("mesh");
        let r = analyze(&open, &AnalyzeOpts::default(), &ctx).expect("analyze");
        assert_eq!(
            fallback_reason(&r),
            Some(MeshFallback::NotClosed { boundary_edges: 3 })
        );
        // Three triangles on one edge: non-manifold.
        let fin = IndexedMesh::new(
            vec![
                p(0.0, 0.0, 0.0),
                p(1.0, 0.0, 0.0),
                p(0.0, 1.0, 0.0),
                p(0.0, -1.0, 0.0),
                p(0.0, 0.0, 1.0),
            ],
            vec![[0, 1, 2], [1, 0, 3], [0, 1, 4]],
        )
        .expect("mesh");
        let r = analyze(&fin, &AnalyzeOpts::default(), &ctx).expect("analyze");
        assert!(
            matches!(fallback_reason(&r), Some(MeshFallback::NonManifold { edges }) if edges >= 1)
        );
        // A closed tetrahedron with one face flipped: not oriented.
        let pts = vec![
            p(0.0, 0.0, 0.0),
            p(1.0, 0.0, 0.0),
            p(0.0, 1.0, 0.0),
            p(0.0, 0.0, 1.0),
        ];
        let good = vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]];
        let tet = IndexedMesh::new(pts.clone(), good.clone()).expect("mesh");
        let r = analyze(&tet, &AnalyzeOpts::default(), &ctx).expect("analyze");
        assert_eq!(fallback_reason(&r), None);
        let mut bad = good;
        bad[0] = [0, 1, 2];
        let tet = IndexedMesh::new(pts, bad).expect("mesh");
        let r = analyze(&tet, &AnalyzeOpts::default(), &ctx).expect("analyze");
        assert!(matches!(
            fallback_reason(&r),
            Some(MeshFallback::NotOriented { .. })
        ));
    }
}
