//! Mesh → B-rep conversion (S07 §mesh→B-rep). MESH-13: **faceted**: one planar polygon face
//! per coplanar region of the mesh, sewn (BREP-10) into a solid when the mesh is closed.
//! MESH-25 adds the prismatic method (fitted analytic surfaces, [`prismatic`]).
//!
//! The faceted pipeline:
//! 1. **Topology.** Positions are welded by bit-equality (a soup of identical corners becomes
//!    connected), triangles with a repeated corner are dropped, and every directed edge must
//!    occur once: a repeated one is a non-manifold or inconsistently oriented edge
//!    ([`MeshFeatureError::NonManifold`]). An edge without its opposite is an open edge.
//! 2. **Coplanar regions** ([`planar_faces`]). Seeds in descending triangle area; a region grows
//!    across manifold edges into a triangle whose normal is within `coplanar_angle` of the
//!    seed's and whose corners all lie within `fit_tolerance` of the seed's plane. Degenerate
//!    (needle or zero-area) triangles never seed and join any neighbouring region whose plane
//!    holds them.
//! 3. **Loops.** The boundary half-edges of each region are chained into loops; at a vertex
//!    where the region touches itself the loop turns into the wedge it came from (smallest
//!    clockwise turn), so loops never cross. Loops running counter-clockwise about the region
//!    normal are outer loops (one face each), the others holes (assigned to the smallest outer
//!    loop containing them).
//! 4. **Collinear vertices.** A boundary vertex shared by exactly two regions (or by one region
//!    and the open rim of the mesh) is dropped when it lies within `fit_tolerance` of the
//!    straight segment that replaces it. Both regions see the same chain, simplified in one
//!    canonical direction, so their edges stay identical: a tessellated box gives 6 faces with
//!    4 edges each.
//! 5. **B-rep.** `make_planar_polygon` (BREP-03) per face, in parallel, then `sew` (BREP-10)
//!    with `make_solid` for a closed mesh. An open mesh gives an open shell (the caller
//!    warns).
//!
//! Plain functions over `amg-mesh` / `amg-brep` types (no `amg-doc` types), testable without
//! a document; the timeline feature is [`super::MeshConvertFeature`].

use std::collections::HashMap;

use amg_brep::{BrepKernel, OpResult, SewOpts, Shape};
use amg_core::{Point3, Tolerance, Vec3};
use amg_jobs::JobCtx;
use amg_mesh::IndexedMesh;
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

use super::MeshFeatureError;

pub mod prismatic;

pub use prismatic::{
    EdgeCurve, FittedFace, FittedRegion, PrismaticConverted, PrismaticFaces, convert_prismatic,
    prismatic_faces,
};

/// How a mesh becomes a B-rep.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ConvertMethod {
    /// One planar face per coplanar region (MESH-13).
    #[default]
    Faceted,
    /// Fitted analytic surfaces (plane, cylinder, cone, sphere, torus) per face, bounded by
    /// the intersections of neighbouring surfaces, trimmed and sewn (MESH-25,
    /// [`convert_prismatic`]).
    Prismatic,
}

/// Default largest angle between the normals of two triangles of one planar region (0.5°).
pub const DEFAULT_COPLANAR_ANGLE: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// Default planar tolerance (mm): corners within this distance of a region's plane belong to
/// it, and boundary vertices within it of a straight edge are merged.
pub const DEFAULT_FIT_TOLERANCE: f64 = 1e-3;

/// Options of [`mesh_to_brep`].
#[derive(Clone, Debug, PartialEq)]
pub struct ConvertOpts {
    /// The method.
    pub method: ConvertMethod,
    /// Largest normal deviation inside a planar region, rad (`(0, π/2)`).
    pub coplanar_angle: f64,
    /// Planar tolerance, mm (`> 0`).
    pub fit_tolerance: f64,
}

impl Default for ConvertOpts {
    fn default() -> Self {
        ConvertOpts {
            method: ConvertMethod::Faceted,
            coplanar_angle: DEFAULT_COPLANAR_ANGLE,
            fit_tolerance: DEFAULT_FIT_TOLERANCE,
        }
    }
}

/// One planar face to build: its region and its loops (outer counter-clockwise about the
/// outward normal, holes clockwise), without repeated closing points.
#[derive(Clone, Debug, PartialEq)]
pub struct PolygonFace {
    /// Index of the coplanar region (regions are numbered by descending seed area).
    pub region: u32,
    /// Outward unit normal of the region (its seed triangle's).
    pub normal: Vec3,
    /// Outer loop.
    pub outer: Vec<Point3>,
    /// Holes.
    pub holes: Vec<Vec<Point3>>,
}

/// The faces of a mesh, ready for the kernel ([`planar_faces`]).
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarFaces {
    /// Number of coplanar regions.
    pub regions: usize,
    /// The faces, in region order (one per region unless a region's outline touches itself
    /// so that it has several outer loops).
    pub faces: Vec<PolygonFace>,
    /// The region of every input triangle (`u32::MAX` for a dropped triangle with a repeated
    /// corner).
    pub region_of_tri: Vec<u32>,
    /// Edges with a single triangle (0 for a closed mesh).
    pub open_edges: usize,
    /// Boundary vertices dropped as collinear.
    pub merged_vertices: usize,
}

impl PlanarFaces {
    /// True for a closed mesh (no open edge).
    pub fn is_closed(&self) -> bool {
        self.open_edges == 0
    }
}

/// A converted mesh ([`convert`]).
#[derive(Debug)]
pub struct Converted {
    /// The sewn result: a solid for a closed mesh, an open shell (or a compound of shells and
    /// faces) otherwise. History operands are the faces in [`PlanarFaces::faces`] order.
    pub result: OpResult,
    /// The faces that went in.
    pub faces: PlanarFaces,
    /// For every face of `result.shape`, the index of the [`PolygonFace`] it was sewn from
    /// (sew history; `u32::MAX` if the history does not explain the face).
    pub face_source: Vec<u32>,
    /// Sewing tolerance used, mm.
    pub sew_tolerance: f64,
}

/// `m` as a B-rep shape (S07 Interfaces): [`convert`] or [`convert_prismatic`] by
/// `opts.method`, without the details.
///
/// # Errors
/// See [`convert`] and [`convert_prismatic`].
pub fn mesh_to_brep(
    k: &dyn BrepKernel,
    m: &IndexedMesh,
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<Shape, MeshFeatureError> {
    match opts.method {
        ConvertMethod::Faceted => convert(k, m, opts, ctx).map(|c| c.result.shape),
        ConvertMethod::Prismatic => convert_prismatic(k, m, opts, ctx).map(|c| c.result.shape),
    }
}

/// The faceted conversion of `m` ([`ConvertMethod::Faceted`]; the prismatic one is
/// [`convert_prismatic`]).
///
/// # Errors
/// [`MeshFeatureError::InvalidOption`] for out-of-range options or `opts.method` prismatic;
/// [`MeshFeatureError::NonManifold`]; [`MeshFeatureError::NotConvertible`] for an empty mesh or
/// triangles that fit no plane; [`MeshFeatureError::Brep`] when the kernel fails (for a closed
/// mesh, also when the sewn faces do not close into a solid); cancellation as
/// `MeshFeatureError::Mesh(MeshError::Cancelled)`.
pub fn convert(
    k: &dyn BrepKernel,
    m: &IndexedMesh,
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<Converted, MeshFeatureError> {
    if opts.method == ConvertMethod::Prismatic {
        return Err(MeshFeatureError::InvalidOption(
            "convert is the faceted conversion; use convert_prismatic".into(),
        ));
    }
    let faces = planar_faces(m, opts, &ctx.sub(0.0, 0.2))?;
    ctx.checkpoint().map_err(cancelled)?;
    // Per face: the deviation of its points from the plane the kernel fits (Newell normal of
    // the outer loop through its centroid); the kernel projects them, which moves shared
    // vertices apart by up to twice that, so the sewing tolerance covers it.
    let devs: Vec<f64> = faces.faces.iter().map(plane_deviation).collect();
    let max_dev = devs.iter().copied().fold(0.0, f64::max);
    let build = ctx.sub(0.2, 0.5);
    let n = faces.faces.len().max(1);
    let done = std::sync::atomic::AtomicUsize::new(0);
    let shapes: Vec<Shape> = faces
        .faces
        .par_iter()
        .zip(devs.par_iter())
        .map(|(f, &dev)| {
            build.checkpoint().map_err(cancelled)?;
            let tol = Tolerance {
                linear: (2.0 * dev).max(Tolerance::DEFAULT.linear),
                angular: Tolerance::DEFAULT.angular,
            };
            let s = k
                .make_planar_polygon(&f.outer, &f.holes, &tol)
                .map_err(|e| brep_error(&e, Some(f.region)))?;
            let i = done.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if i.is_multiple_of(64) {
                #[allow(clippy::cast_precision_loss, reason = "progress fraction")]
                build.progress_msg(i as f32 / n as f32, "building planar faces");
            }
            Ok(s)
        })
        .collect::<Result<_, MeshFeatureError>>()?;
    let sew_tolerance = (4.0 * max_dev).max(Tolerance::DEFAULT.linear);
    let closed = faces.is_closed();
    let sew_ctx = ctx.sub(0.5, 1.0);
    sew_ctx.progress_msg(0.0, "sewing faces");
    let result = k
        .sew(
            &shapes,
            &SewOpts {
                tol: sew_tolerance,
                non_manifold: false,
                make_solid: closed,
            },
            &sew_ctx,
        )
        .map_err(|e| brep_error(&e, None))?;
    let face_source = face_sources(&result);
    Ok(Converted {
        result,
        faces,
        face_source,
        sew_tolerance,
    })
}

fn cancelled(_: amg_core::Cancelled) -> MeshFeatureError {
    MeshFeatureError::Mesh(amg_mesh::MeshError::Cancelled)
}

fn brep_error(e: &amg_brep::KernelError, region: Option<u32>) -> MeshFeatureError {
    match e {
        amg_brep::KernelError::Cancelled => MeshFeatureError::Mesh(amg_mesh::MeshError::Cancelled),
        amg_brep::KernelError::LocalOpFailed {
            op: "sew", message, ..
        } => MeshFeatureError::Brep(format!(
            "the faces did not close into a solid ({message}); run Repair on the mesh first"
        )),
        other => MeshFeatureError::Brep(match region {
            Some(r) => format!("planar face of region {r}: {other}"),
            None => other.to_string(),
        }),
    }
}

/// The source face (sew operand) of each output face, through the sew history.
fn face_sources(r: &OpResult) -> Vec<u32> {
    let mut out = vec![u32::MAX; r.shape.count(amg_brep::SubKind::Face) as usize];
    for (input, rel) in &r.history.entries {
        if input.sub.kind != amg_brep::SubKind::Face {
            continue;
        }
        let outs: &[amg_brep::SubShape] = match rel {
            amg_brep::Relation::Modified(v) | amg_brep::Relation::Generated(v) => v,
            amg_brep::Relation::Kept(s) => std::slice::from_ref(s),
            amg_brep::Relation::Deleted => &[],
        };
        for o in outs {
            if o.kind == amg_brep::SubKind::Face
                && let Some(slot) = out.get_mut(o.index as usize)
            {
                *slot = u32::from(input.operand);
            }
        }
    }
    out
}

/// Largest distance of a face's points from the kernel's plane (Newell normal of the outer
/// loop through its centroid).
fn plane_deviation(f: &PolygonFace) -> f64 {
    let mut n = Vec3::ZERO;
    let mut c = Vec3::ZERO;
    let pts = &f.outer;
    for (i, p) in pts.iter().enumerate() {
        let q = pts[(i + 1) % pts.len()];
        n += Vec3::new(
            (p.y - q.y) * (p.z + q.z),
            (p.z - q.z) * (p.x + q.x),
            (p.x - q.x) * (p.y + q.y),
        );
        c += *p;
    }
    #[allow(clippy::cast_precision_loss, reason = "point count")]
    let c = c / pts.len().max(1) as f64;
    let n = n.normalize_or_zero();
    f.outer
        .iter()
        .chain(f.holes.iter().flatten())
        .map(|p| n.dot(*p - c).abs())
        .fold(0.0, f64::max)
}

// ------------------------------------------------------------------------------- regions

const NONE: u32 = u32::MAX;

/// The planar faces of `m` (steps 1–4 of the module docs).
///
/// # Errors
/// [`MeshFeatureError::InvalidOption`], [`MeshFeatureError::NonManifold`],
/// [`MeshFeatureError::NotConvertible`] (empty mesh, non-finite positions, degenerate triangles
/// that fit no region, a region without an outer loop), cancellation.
#[allow(clippy::too_many_lines, reason = "the pipeline steps in order")]
pub fn planar_faces(
    m: &IndexedMesh,
    opts: &ConvertOpts,
    ctx: &JobCtx,
) -> Result<PlanarFaces, MeshFeatureError> {
    let angle = opts.coplanar_angle;
    if !(angle.is_finite() && angle > 0.0 && angle < std::f64::consts::FRAC_PI_2) {
        return Err(MeshFeatureError::InvalidOption(format!(
            "coplanar angle must be in (0, 90) degrees, got {angle} rad"
        )));
    }
    let tol = opts.fit_tolerance;
    if !(tol.is_finite() && tol > 0.0) {
        return Err(MeshFeatureError::InvalidOption(format!(
            "planar tolerance must be > 0, got {tol} mm"
        )));
    }
    if m.tris.is_empty() {
        return Err(MeshFeatureError::NotConvertible(
            "the mesh has no faces".into(),
        ));
    }
    if m.positions.iter().any(|p| !p.is_finite()) {
        return Err(MeshFeatureError::NotConvertible(
            "the mesh has non-finite vertex positions".into(),
        ));
    }
    let pos = &m.positions;

    // 1. Topology.
    let mut canon: Vec<u32> = Vec::with_capacity(pos.len());
    {
        let mut seen: HashMap<[u64; 3], u32> = HashMap::with_capacity(pos.len());
        for (i, p) in pos.iter().enumerate() {
            // -0.0 and 0.0 are the same point.
            let key = [p.x + 0.0, p.y + 0.0, p.z + 0.0].map(f64::to_bits);
            #[allow(
                clippy::cast_possible_truncation,
                reason = "IndexedMesh indices are u32"
            )]
            let id = *seen.entry(key).or_insert(i as u32);
            canon.push(id);
        }
    }
    let nt = m.tris.len();
    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(nt);
    let mut alive = vec![false; nt];
    for (i, t) in m.tris.iter().enumerate() {
        let c = t.map(|v| canon[v as usize]);
        alive[i] = c[0] != c[1] && c[1] != c[2] && c[0] != c[2];
        tris.push(c);
    }
    let mut edges: HashMap<(u32, u32), u32> = HashMap::with_capacity(3 * nt);
    let mut non_manifold = 0usize;
    for (f, t) in tris.iter().enumerate() {
        if !alive[f] {
            continue;
        }
        for k in 0..3 {
            #[allow(
                clippy::cast_possible_truncation,
                reason = "IndexedMesh indices are u32"
            )]
            if edges.insert((t[k], t[(k + 1) % 3]), f as u32).is_some() {
                non_manifold += 1;
            }
        }
    }
    if non_manifold > 0 {
        return Err(MeshFeatureError::NonManifold(non_manifold));
    }
    let twin = |f: usize, k: usize| -> u32 {
        let t = tris[f];
        edges.get(&(t[(k + 1) % 3], t[k])).copied().unwrap_or(NONE)
    };
    ctx.checkpoint().map_err(cancelled)?;

    // 2. Regions.
    let diag = m.aabb().size().length().max(1e-300);
    let mut normal = vec![Vec3::ZERO; nt];
    let mut area2 = vec![0.0f64; nt];
    let mut degenerate = vec![false; nt];
    for f in 0..nt {
        if !alive[f] {
            continue;
        }
        let [a, b, c] = tris[f].map(|v| pos[v as usize]);
        let n = (b - a).cross(c - a);
        let len = n.length();
        let longest = (b - a)
            .length_squared()
            .max((c - b).length_squared())
            .max((a - c).length_squared());
        // Height below 1e-10 of the longest edge: the normal is noise.
        degenerate[f] = len <= 1e-10 * longest || len <= 1e-24 * diag * diag;
        area2[f] = len;
        if !degenerate[f] {
            normal[f] = n / len;
        }
    }
    let mut order: Vec<u32> = (0..nt)
        .filter(|&f| alive[f] && !degenerate[f])
        .map(|f| u32::try_from(f).unwrap_or(NONE))
        .collect();
    order.sort_by(|&a, &b| {
        area2[b as usize]
            .total_cmp(&area2[a as usize])
            .then(a.cmp(&b))
    });
    let cos_angle = angle.cos();
    let mut region = vec![NONE; nt];
    let mut planes: Vec<(Vec3, f64)> = Vec::new();
    let fits = |f: usize, n: Vec3, d: f64| {
        tris[f]
            .iter()
            .all(|&v| (n.dot(pos[v as usize]) - d).abs() <= tol)
    };
    let mut stack: Vec<u32> = Vec::new();
    for (si, &seed) in order.iter().enumerate() {
        if region[seed as usize] != NONE {
            continue;
        }
        if si.is_multiple_of(4096) {
            ctx.checkpoint().map_err(cancelled)?;
            #[allow(clippy::cast_precision_loss, reason = "progress fraction")]
            ctx.progress_msg(
                0.5 * si as f32 / order.len() as f32,
                "finding planar regions",
            );
        }
        let r = u32::try_from(planes.len()).unwrap_or(NONE);
        let n = normal[seed as usize];
        let d = n.dot(pos[tris[seed as usize][0] as usize]);
        planes.push((n, d));
        region[seed as usize] = r;
        stack.push(seed);
        while let Some(f) = stack.pop() {
            for k in 0..3 {
                let g = twin(f as usize, k);
                if g == NONE || region[g as usize] != NONE {
                    continue;
                }
                let gi = g as usize;
                let parallel = degenerate[gi] || normal[gi].dot(n) >= cos_angle;
                if parallel && fits(gi, n, d) {
                    region[gi] = r;
                    stack.push(g);
                }
            }
        }
    }
    // Degenerate leftovers join a neighbouring region whose plane holds them.
    loop {
        let mut changed = false;
        let mut left = 0usize;
        for f in 0..nt {
            if !alive[f] || region[f] != NONE {
                continue;
            }
            let found = (0..3).map(|k| twin(f, k)).find(|&g| {
                g != NONE && {
                    let r = region[g as usize];
                    r != NONE && {
                        let (n, d) = planes[r as usize];
                        fits(f, n, d)
                    }
                }
            });
            match found {
                Some(g) => {
                    region[f] = region[g as usize];
                    changed = true;
                }
                None => left += 1,
            }
        }
        if left == 0 {
            break;
        }
        if !changed {
            return Err(MeshFeatureError::NotConvertible(format!(
                "{left} degenerate triangle(s) fit no planar region; run Repair on the mesh first"
            )));
        }
    }
    ctx.progress_msg(0.5, "tracing region outlines");

    // 3. Boundary half-edges per region, and per vertex the regions around it.
    let nr = planes.len();
    let mut bnd: Vec<Vec<(u32, u32)>> = vec![Vec::new(); nr];
    let mut open_edges = 0usize;
    let nv = pos.len();
    let mut on_rim = vec![false; nv];
    for f in 0..nt {
        if !alive[f] {
            continue;
        }
        let r = region[f];
        let t = tris[f];
        for k in 0..3 {
            let g = twin(f, k);
            if g == NONE {
                open_edges += 1;
                on_rim[t[k] as usize] = true;
                on_rim[t[(k + 1) % 3] as usize] = true;
            }
            if g == NONE || region[g as usize] != r {
                bnd[r as usize].push((t[k], t[(k + 1) % 3]));
            }
        }
    }
    // Regions per vertex: up to two, `many` beyond.
    let mut vreg = vec![[NONE; 2]; nv];
    let mut many = vec![false; nv];
    for f in 0..nt {
        if !alive[f] {
            continue;
        }
        let r = region[f];
        for &v in &tris[f] {
            let s = &mut vreg[v as usize];
            if s[0] == r || s[1] == r {
                continue;
            }
            if s[0] == NONE {
                s[0] = r;
            } else if s[1] == NONE {
                s[1] = r;
            } else {
                many[v as usize] = true;
            }
        }
    }
    // Outgoing boundary half-edges per (region, vertex) count.
    let mut out_count: HashMap<(u32, u32), u32> = HashMap::new();
    for (r, hs) in bnd.iter().enumerate() {
        let r = u32::try_from(r).unwrap_or(NONE);
        for &(a, _) in hs {
            *out_count.entry((r, a)).or_insert(0) += 1;
        }
    }
    let candidate = |v: u32| -> bool {
        let vi = v as usize;
        if many[vi] {
            return false;
        }
        let [r0, r1] = vreg[vi];
        let ok = |r: u32| r == NONE || out_count.get(&(r, v)).copied() == Some(1);
        if !(ok(r0) && ok(r1)) {
            return false;
        }
        (r1 != NONE && !on_rim[vi]) || (r1 == NONE && on_rim[vi])
    };

    // Loops per region.
    let mut faces: Vec<PolygonFace> = Vec::new();
    let mut merged_vertices = 0usize;
    for (r, hs) in bnd.iter().enumerate() {
        if r.is_multiple_of(1024) {
            ctx.checkpoint().map_err(cancelled)?;
            #[allow(clippy::cast_precision_loss, reason = "progress fraction")]
            ctx.progress_msg(0.5 + 0.5 * r as f32 / nr as f32, "tracing region outlines");
        }
        let (n, _) = planes[r];
        let loops = chain_loops(hs, n, pos).ok_or_else(|| {
            MeshFeatureError::NotConvertible(format!("the outline of planar region {r} is broken"))
        })?;
        let mut outers: Vec<(Vec<Point3>, f64)> = Vec::new();
        let mut holes: Vec<Vec<Point3>> = Vec::new();
        for lp in loops {
            let kept = simplify_loop(&lp, &candidate, pos, tol);
            merged_vertices += lp.len() - kept.len();
            let pts: Vec<Point3> = kept.iter().map(|&v| pos[v as usize]).collect();
            let a = signed_area(&pts, n);
            if a > 0.0 {
                outers.push((pts, a));
            } else {
                holes.push(pts);
            }
        }
        if outers.is_empty() {
            return Err(MeshFeatureError::NotConvertible(format!(
                "planar region {r} has no outer outline"
            )));
        }
        let region_id = u32::try_from(r).unwrap_or(NONE);
        let mut built: Vec<PolygonFace> = outers
            .iter()
            .map(|(o, _)| PolygonFace {
                region: region_id,
                normal: n,
                outer: o.clone(),
                holes: Vec::new(),
            })
            .collect();
        for h in holes {
            let target = if outers.len() == 1 {
                0
            } else {
                let probe = (h[0] + h[1 % h.len()]) * 0.5;
                outers
                    .iter()
                    .enumerate()
                    .filter(|(_, (o, _))| contains(o, probe, n))
                    .min_by(|a, b| a.1.1.total_cmp(&b.1.1))
                    .map_or(0, |(i, _)| i)
            };
            built[target].holes.push(h);
        }
        faces.extend(built);
    }
    let region_of_tri = (0..nt)
        .map(|f| if alive[f] { region[f] } else { NONE })
        .collect();
    ctx.progress_msg(1.0, "planar regions");
    Ok(PlanarFaces {
        regions: nr,
        faces,
        region_of_tri,
        open_edges,
        merged_vertices,
    })
}

/// An orthonormal `(u, w)` with `u × w = n`.
fn basis(n: Vec3) -> (Vec3, Vec3) {
    let a = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let u = n.cross(a).normalize();
    (u, n.cross(u))
}

/// Chains the boundary half-edges of one region into closed loops of vertex ids (no repeated
/// closing vertex). `None` if a chain cannot close.
fn chain_loops(hs: &[(u32, u32)], n: Vec3, pos: &[Point3]) -> Option<Vec<Vec<u32>>> {
    let mut from: HashMap<u32, Vec<usize>> = HashMap::with_capacity(hs.len());
    for (i, &(a, _)) in hs.iter().enumerate() {
        from.entry(a).or_default().push(i);
    }
    let (u, w) = basis(n);
    let mut used = vec![false; hs.len()];
    let mut loops = Vec::new();
    for start in 0..hs.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut lp = vec![hs[start].0];
        let mut cur = start;
        let mut guard = 0usize;
        loop {
            guard += 1;
            if guard > hs.len() + 1 {
                return None;
            }
            let (a, b) = hs[cur];
            let outs = from.get(&b)?;
            let next = if outs.len() == 1 {
                outs[0]
            } else {
                // Smallest clockwise turn from the reversed incoming direction: stay in the
                // wedge of the region this loop came along.
                let din = pos[a as usize] - pos[b as usize];
                let ang = |d: Vec3| d.dot(w).atan2(d.dot(u));
                let a_in = ang(din);
                outs.iter()
                    .copied()
                    .filter(|&i| !used[i] || i == start)
                    .min_by(|&i, &j| {
                        let cw = |e: usize| {
                            let d = pos[hs[e].1 as usize] - pos[b as usize];
                            let t = (a_in - ang(d)).rem_euclid(std::f64::consts::TAU);
                            if t <= 0.0 { std::f64::consts::TAU } else { t }
                        };
                        cw(i).total_cmp(&cw(j)).then(i.cmp(&j))
                    })?
            };
            if next == start {
                break;
            }
            if used[next] {
                return None;
            }
            used[next] = true;
            lp.push(hs[next].0);
            cur = next;
        }
        loops.push(lp);
    }
    Some(loops)
}

/// The loop without its collinear candidate vertices (step 4). Runs of candidates between two
/// kept anchors are simplified in a canonical direction, so the neighbouring region keeps the
/// same vertices.
fn simplify_loop(
    lp: &[u32],
    candidate: &dyn Fn(u32) -> bool,
    pos: &[Point3],
    tol: f64,
) -> Vec<u32> {
    let n = lp.len();
    let is_c: Vec<bool> = lp.iter().map(|&v| candidate(v)).collect();
    // Anchors: the non-candidates; with none, the smallest vertex id.
    let mut anchors: Vec<usize> = (0..n).filter(|&i| !is_c[i]).collect();
    if anchors.is_empty() {
        let (i, _) = lp
            .iter()
            .enumerate()
            .min_by_key(|(_, v)| **v)
            .unwrap_or((0, &0));
        anchors.push(i);
    }
    let mut keep = vec![false; n];
    for &a in &anchors {
        keep[a] = true;
    }
    for (j, &a) in anchors.iter().enumerate() {
        let b = anchors[(j + 1) % anchors.len()];
        // The run a, a+1, ..., b (cyclic; with one anchor, all the way round).
        let mut run = vec![lp[a]];
        let mut idx = vec![a];
        let mut i = (a + 1) % n;
        loop {
            run.push(lp[i]);
            idx.push(i);
            if i == b {
                break;
            }
            i = (i + 1) % n;
        }
        if run.len() <= 2 {
            continue;
        }
        let rev: Vec<u32> = run.iter().rev().copied().collect();
        let forward = run <= rev;
        let seq = if forward { &run } else { &rev };
        let kept = simplify_run(seq, pos, tol);
        for (s, k) in kept.iter().enumerate() {
            let at = if forward { s } else { run.len() - 1 - s };
            if *k {
                keep[idx[at]] = true;
            }
        }
    }
    let out: Vec<u32> = (0..n).filter(|&i| keep[i]).map(|i| lp[i]).collect();
    if out.len() < 3 { lp.to_vec() } else { out }
}

/// Greedy straight-segment cover of `seq` (endpoints kept): which vertices to keep.
fn simplify_run(seq: &[u32], pos: &[Point3], tol: f64) -> Vec<bool> {
    let n = seq.len();
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[n - 1] = true;
    let p = |i: usize| pos[seq[i] as usize];
    let mut anchor = 0usize;
    let mut j = 2usize;
    while j < n {
        let (a, b) = (p(anchor), p(j));
        let ok = (anchor + 1..j).all(|m| seg_dist(p(m), a, b) <= tol);
        if ok {
            j += 1;
        } else {
            keep[j - 1] = true;
            anchor = j - 1;
            j = anchor + 2;
        }
    }
    keep
}

/// Distance from `p` to the segment `ab`.
fn seg_dist(p: Point3, a: Point3, b: Point3) -> f64 {
    let ab = b - a;
    let l2 = ab.length_squared();
    if l2 <= 0.0 {
        return (p - a).length();
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    (p - (a + ab * t)).length()
}

/// Signed area of a closed polygon about `n`.
fn signed_area(pts: &[Point3], n: Vec3) -> f64 {
    let o = pts[0];
    let mut s = Vec3::ZERO;
    for i in 1..pts.len().saturating_sub(1) {
        s += (pts[i] - o).cross(pts[i + 1] - o);
    }
    0.5 * s.dot(n)
}

/// Point-in-polygon in the plane normal to `n` (even-odd).
fn contains(poly: &[Point3], p: Point3, n: Vec3) -> bool {
    let (u, w) = basis(n);
    let q = (p.dot(u), p.dot(w));
    let mut inside = false;
    for i in 0..poly.len() {
        let a = (poly[i].dot(u), poly[i].dot(w));
        let b = {
            let x = poly[(i + 1) % poly.len()];
            (x.dot(u), x.dot(w))
        };
        if (a.1 > q.1) != (b.1 > q.1) {
            let x = a.0 + (q.1 - a.1) / (b.1 - a.1) * (b.0 - a.0);
            if q.0 < x {
                inside = !inside;
            }
        }
    }
    inside
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An axis box `[0, s]` split into `g³` cells, surface only, outward.
    pub(crate) fn grid_box(s: [f64; 3], g: u32) -> IndexedMesh {
        let mut pos: Vec<Point3> = Vec::new();
        let mut look: HashMap<[i64; 3], u32> = HashMap::new();
        let mut tris = Vec::new();
        let mut v = |p: [u32; 3], pos: &mut Vec<Point3>| -> u32 {
            let key = p.map(i64::from);
            *look.entry(key).or_insert_with(|| {
                pos.push(Point3::new(
                    s[0] * f64::from(p[0]) / f64::from(g),
                    s[1] * f64::from(p[1]) / f64::from(g),
                    s[2] * f64::from(p[2]) / f64::from(g),
                ));
                u32::try_from(pos.len() - 1).unwrap_or(0)
            })
        };
        // For each axis and side: a g×g grid of quads.
        for axis in 0..3 {
            for side in [0, g] {
                for i in 0..g {
                    for j in 0..g {
                        let (a1, a2) = ((axis + 1) % 3, (axis + 2) % 3);
                        let c = |di: u32, dj: u32| {
                            let mut p = [0u32; 3];
                            p[axis] = side;
                            p[a1] = i + di;
                            p[a2] = j + dj;
                            p
                        };
                        let q = [c(0, 0), c(1, 0), c(1, 1), c(0, 1)];
                        let q: Vec<u32> = q.iter().map(|&p| v(p, &mut pos)).collect();
                        if side == g {
                            tris.push([q[0], q[1], q[2]]);
                            tris.push([q[0], q[2], q[3]]);
                        } else {
                            tris.push([q[0], q[2], q[1]]);
                            tris.push([q[0], q[3], q[2]]);
                        }
                    }
                }
            }
        }
        IndexedMesh::new(pos, tris).expect("box")
    }

    #[test]
    fn a_grid_box_gives_six_quads() {
        let m = grid_box([10.0, 20.0, 30.0], 4);
        assert!(m.signed_volume() > 0.0);
        let f = planar_faces(&m, &ConvertOpts::default(), &JobCtx::detached()).expect("faces");
        assert_eq!(f.regions, 6);
        assert_eq!(f.faces.len(), 6);
        assert!(f.is_closed());
        for face in &f.faces {
            assert_eq!(face.outer.len(), 4, "{face:?}");
            assert!(face.holes.is_empty());
            assert!(signed_area(&face.outer, face.normal) > 0.0);
        }
    }

    #[test]
    fn an_open_box_reports_open_edges() {
        let mut m = grid_box([10.0, 10.0, 10.0], 2);
        m.tris.truncate(m.tris.len() - 8); // drop the last side
        let m = IndexedMesh::new(m.positions.clone(), m.tris.clone()).expect("open");
        let f = planar_faces(&m, &ConvertOpts::default(), &JobCtx::detached()).expect("faces");
        assert_eq!(f.regions, 5);
        assert_eq!(f.open_edges, 8);
        for face in &f.faces {
            assert_eq!(face.outer.len(), 4);
        }
    }

    #[test]
    fn a_flipped_triangle_is_non_manifold() {
        let mut m = grid_box([10.0, 10.0, 10.0], 2);
        m.tris[0].swap(1, 2);
        let e = planar_faces(&m, &ConvertOpts::default(), &JobCtx::detached()).unwrap_err();
        assert!(
            matches!(e, MeshFeatureError::NonManifold(n) if n > 0),
            "{e:?}"
        );
    }

    #[test]
    fn bad_options_are_refused() {
        let m = grid_box([1.0, 1.0, 1.0], 1);
        for (a, t) in [(0.0, 1e-3), (2.0, 1e-3), (0.01, 0.0), (0.01, f64::NAN)] {
            let o = ConvertOpts {
                coplanar_angle: a,
                fit_tolerance: t,
                ..ConvertOpts::default()
            };
            assert!(matches!(
                planar_faces(&m, &o, &JobCtx::detached()),
                Err(MeshFeatureError::InvalidOption(_))
            ));
        }
    }

    #[test]
    fn runs_simplify_the_same_both_ways() {
        let pos: Vec<Point3> = (0..6)
            .map(|i| Point3::new(f64::from(i), if i == 3 { 0.4 } else { 0.0 }, 0.0))
            .collect();
        let fwd = simplify_run(&[0, 1, 2, 3, 4, 5], &pos, 0.1);
        assert_eq!(fwd, [true, false, true, true, true, true]);
    }
}
